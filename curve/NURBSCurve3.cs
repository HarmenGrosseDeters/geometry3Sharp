// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#nullable enable
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using g3.CoreMathPort;

namespace g3
{
    /// <summary>
    /// Rational 3D B-spline (NURBS) curve with exact Cox-de Boor evaluation, derivatives up to third order,
    /// Boehm knot insertion, adaptive chord/angle tessellation, and closest-point projection.
    /// Evaluation is performed in relative shifted and power-of-two scaled homogeneous 4D coordinates to preserve
    /// accuracy far from the origin and avoid overflow or underflow at extreme coordinate and weight scales.
    /// Thread-safe for concurrent read-only evaluation (no mutable evaluation buffers).
    /// Clean-room implementation from Piegl and Tiller, <i>The NURBS Book</i>, 2nd ed., Springer, 1997.
    /// </summary>
    public class NURBSCurve3 : IParametricCurve3d
    {
        /// <summary> Hard upper bound on samples returned by <see cref="SampleUniform"/>. </summary>
        public const int MaxUniformSamples = 1_000_000;

        const int MaxAdaptiveDepth = 24;

        // 8-point Gauss-Legendre nodes and weights on [-1, 1] for deterministic arc-length quadrature.
        static readonly double[] GlNodes = {
            -0.96028985649753623, -0.79666647741362674, -0.52553240991632899, -0.18343464249564980,
             0.18343464249564980,  0.52553240991632899,  0.79666647741362674,  0.96028985649753623
        };
        static readonly double[] GlWeights = {
            0.10122853629037626, 0.22238103445337447, 0.31370664587788729, 0.36268378337836198,
            0.36268378337836198, 0.31370664587788729, 0.22238103445337447, 0.10122853629037626
        };

        int degree;
        Vector3d[] controlPoints;
        double[] weights;
        double[] knots;
        bool isClosed;
        bool isPeriodic;

        // Relative shifted & power-of-two scaled representation (rebuilt on construction and Reverse).
        Vector3d origin;
        Vector3d[] relPoints;
        double[] relKnots;
        double[] uniqueRelKnots;
        int shiftExp;
        double knotShift;
        int knotExp;
        double domainMin;
        double domainMax;
        double domainLength;
        double relDomainMax;

        // Lazily computed arc-length cache (invalidated by Reverse).
        object arcLengthLock = new object();
        double[]? spanArcOffsets;
        double cachedArcLength = -1.0;

        /// <summary> Polynomial degree p (&gt;= 1, &lt; <see cref="ControlPointCount"/>). </summary>
        public int Degree => degree;

        /// <summary> Number of control points (including wrapped control points on periodic curves). </summary>
        public int ControlPointCount => controlPoints.Length;

        /// <summary> True if the curve represents a closed loop. </summary>
        public bool IsClosed => isClosed;

        /// <summary> True if the curve uses periodic uniform knot wrapping over [<see cref="DomainMin"/>, <see cref="DomainMax"/>]. </summary>
        public bool IsPeriodic => isPeriodic;

        /// <summary> Start of the valid parameter domain (<c>Knots[Degree]</c>). </summary>
        public double DomainMin => domainMin;

        /// <summary> End of the valid parameter domain (<c>Knots[ControlPointCount]</c>). </summary>
        public double DomainMax => domainMax;

        /// <summary> Length of the valid parameter domain (<c>DomainMax - DomainMin</c>). </summary>
        public double DomainLength => domainLength;

        /// <summary> Read-only view of the control points. </summary>
        public IReadOnlyList<Vector3d> ControlPoints { get; private set; }

        /// <summary> Read-only view of the positive rational weights. </summary>
        public IReadOnlyList<double> Weights { get; private set; }

        /// <summary> Read-only view of the non-decreasing knot vector. </summary>
        public IReadOnlyList<double> Knots { get; private set; }

        /// <inheritdoc />
        public double ParamLength => domainLength;

        /// <inheritdoc />
        public bool HasArcLength => true;

        /// <summary>
        /// Total arc length computed via adaptive 8-point Gauss-Legendre quadrature per non-empty knot span.
        /// </summary>
        public double ArcLength
        {
            get {
                EnsureArcLengthCache();
                return cachedArcLength;
            }
        }

        /// <summary>
        /// Constructs a rational 3D B-spline curve with an explicit knot vector.
        /// </summary>
        /// <param name="degree">Curve degree (&gt;= 1 and &lt; control point count).</param>
        /// <param name="controlPoints">Finite 3D control points.</param>
        /// <param name="knots">Non-decreasing finite knot vector of length <c>controlPoints.Count + degree + 1</c>.</param>
        /// <param name="weights">Optional positive finite weights (defaults to all 1.0 when null).</param>
        /// <param name="isClosed">Marks whether the curve represents a closed loop.</param>
        public NURBSCurve3(
            int degree,
            IReadOnlyList<Vector3d> controlPoints,
            IReadOnlyList<double> knots,
            IReadOnlyList<double>? weights = null,
            bool isClosed = false)
            : this(degree, CopyPoints(controlPoints), CopyWeights(weights, controlPoints), CopyKnots(knots), isClosed, isPeriodic: false)
        {
        }

        NURBSCurve3(
            int degree,
            Vector3d[] controlPoints,
            double[] weights,
            double[] knots,
            bool isClosed,
            bool isPeriodic)
        {
            Validate(degree, controlPoints, weights, knots);
            this.degree = degree;
            this.controlPoints = controlPoints;
            this.weights = weights;
            this.knots = knots;
            this.isClosed = isClosed;
            this.isPeriodic = isPeriodic;
            this.relPoints = Array.Empty<Vector3d>();
            this.relKnots = Array.Empty<double>();
            this.uniqueRelKnots = Array.Empty<double>();
            this.ControlPoints = new ReadOnlyCollection<Vector3d>(this.controlPoints);
            this.Weights = new ReadOnlyCollection<double>(this.weights);
            this.Knots = new ReadOnlyCollection<double>(this.knots);
            RebuildCache();
        }

        static Vector3d[] CopyPoints(IReadOnlyList<Vector3d> src)
        {
            if (src == null) throw new ArgumentNullException(nameof(src));
            var dst = new Vector3d[src.Count];
            for (int i = 0; i < src.Count; ++i) dst[i] = src[i];
            return dst;
        }

        static double[] CopyWeights(IReadOnlyList<double>? src, IReadOnlyList<Vector3d> pts)
        {
            if (pts == null) throw new ArgumentNullException(nameof(pts));
            if (src == null) {
                var ones = new double[pts.Count];
                for (int i = 0; i < ones.Length; ++i) ones[i] = 1.0;
                return ones;
            }
            var dst = new double[src.Count];
            for (int i = 0; i < src.Count; ++i) dst[i] = src[i];
            return dst;
        }

        static double[] CopyKnots(IReadOnlyList<double> src)
        {
            if (src == null) throw new ArgumentNullException(nameof(src));
            var dst = new double[src.Count];
            for (int i = 0; i < src.Count; ++i) dst[i] = src[i];
            return dst;
        }

        static void Validate(int degree, Vector3d[] pts, double[] w, double[] u)
        {
            if (degree < 1)
                throw new ArgumentOutOfRangeException(nameof(degree), "NURBSCurve3 degree must be at least 1.");
            if (pts.Length <= degree)
                throw new ArgumentException("Control point count must exceed degree.", nameof(pts));
            if (w.Length != pts.Length)
                throw new ArgumentException("Weights count must match control point count.", nameof(w));
            long expectedKnots = (long)pts.Length + degree + 1;
            if (u.Length != expectedKnots)
                throw new ArgumentException("Knots count must equal controlPointCount + degree + 1.", nameof(u));

            for (int i = 0; i < pts.Length; ++i) {
                if (!pts[i].IsFinite)
                    throw new ArgumentException("Control points must be finite.", nameof(pts));
                if (!(w[i] > 0.0) || !MathUtil.IsFinite(w[i]))
                    throw new ArgumentException("Control weights must be strictly positive and finite.", nameof(w));
            }
            for (int i = 0; i < u.Length; ++i) {
                if (!MathUtil.IsFinite(u[i]))
                    throw new ArgumentException("Knots must be finite.", nameof(u));
                if (i > 0 && u[i] < u[i - 1])
                    throw new ArgumentException("Knot vector must be non-decreasing.", nameof(u));
            }
            if (!(u[degree] < u[pts.Length]))
                throw new ArgumentException("Parameter domain [knots[degree], knots[controlPointCount]] must have positive length.", nameof(u));
        }

        /// <summary>
        /// Creates a clamped open uniform B-spline / NURBS curve over domain [0, 1].
        /// </summary>
        public static NURBSCurve3 CreateOpenUniform(
            int degree,
            IReadOnlyList<Vector3d> controlPoints,
            IReadOnlyList<double>? weights = null)
        {
            if (controlPoints == null) throw new ArgumentNullException(nameof(controlPoints));
            if (degree < 1) throw new ArgumentOutOfRangeException(nameof(degree), "Degree must be at least 1.");
            int count = controlPoints.Count;
            if (count <= degree)
                throw new ArgumentException("Control point count must exceed degree.", nameof(controlPoints));

            int knotCount = count + degree + 1;
            var knots = new double[knotCount];
            int spans = count - degree;
            for (int i = 0; i <= degree; ++i)
                knots[i] = 0.0;
            for (int i = 1; i < spans; ++i)
                knots[degree + i] = (double)i / spans;
            for (int i = count; i < knotCount; ++i)
                knots[i] = 1.0;

            return new NURBSCurve3(degree, CopyPoints(controlPoints), CopyWeights(weights, controlPoints), knots, isClosed: false, isPeriodic: false);
        }

        /// <summary>
        /// Creates a valid C^(degree-1) periodic closed uniform B-spline / NURBS loop over domain [0, 1].
        /// Replicates the first <paramref name="degree"/> control points and weights with uniform periodic knots,
        /// avoiding the broken loop handling present in <see cref="NURBSCurve2"/>.
        /// </summary>
        public static NURBSCurve3 CreatePeriodicClosed(
            int degree,
            IReadOnlyList<Vector3d> uniqueControlPoints,
            IReadOnlyList<double>? weights = null)
        {
            if (uniqueControlPoints == null) throw new ArgumentNullException(nameof(uniqueControlPoints));
            if (degree < 1) throw new ArgumentOutOfRangeException(nameof(degree), "Degree must be at least 1.");
            int m = uniqueControlPoints.Count;
            if (m < 3)
                throw new ArgumentException("Periodic closed NURBS loop requires at least 3 unique control points.", nameof(uniqueControlPoints));
            if (weights != null && weights.Count != m)
                throw new ArgumentException("Weights count must match unique control point count.", nameof(weights));

            int totalCount = m + degree;
            var pts = new Vector3d[totalCount];
            var w = new double[totalCount];
            for (int i = 0; i < totalCount; ++i) {
                int src = i % m;
                pts[i] = uniqueControlPoints[src];
                w[i] = weights != null ? weights[src] : 1.0;
            }

            int knotCount = totalCount + degree + 1;
            var knots = new double[knotCount];
            for (int k = 0; k < knotCount; ++k)
                knots[k] = (double)(k - degree) / m;

            return new NURBSCurve3(degree, pts, w, knots, isClosed: true, isPeriodic: true);
        }

        /// <summary>
        /// Creates an exact rational quadratic NURBS circular arc in the plane spanned by <paramref name="xAxis"/>
        /// and <paramref name="yAxis"/> (orthonormalized via Gram-Schmidt). Follows Piegl and Tiller, Section 7.5.
        /// </summary>
        public static NURBSCurve3 CreateCircularArc(
            Vector3d center,
            Vector3d xAxis,
            Vector3d yAxis,
            double radius,
            double startAngleRadians,
            double sweepAngleRadians)
        {
            if (!center.IsFinite) throw new ArgumentException("Center must be finite.", nameof(center));
            if (!xAxis.IsFinite) throw new ArgumentException("xAxis must be finite.", nameof(xAxis));
            if (!yAxis.IsFinite) throw new ArgumentException("yAxis must be finite.", nameof(yAxis));
            if (!(radius > 0.0) || !MathUtil.IsFinite(radius))
                throw new ArgumentOutOfRangeException(nameof(radius), "Radius must be strictly positive and finite.");
            if (!MathUtil.IsFinite(startAngleRadians))
                throw new ArgumentOutOfRangeException(nameof(startAngleRadians), "Start angle must be finite.");
            if (!MathUtil.IsFinite(sweepAngleRadians) || sweepAngleRadians == 0.0)
                throw new ArgumentOutOfRangeException(nameof(sweepAngleRadians), "Sweep angle must be finite and non-zero.");

            double absSweep = Math.Abs(sweepAngleRadians);
            if (absSweep > 2.0 * Math.PI + 1e-12)
                throw new ArgumentOutOfRangeException(nameof(sweepAngleRadians), "Sweep angle magnitude cannot exceed 2*PI.");
            bool closed = absSweep >= 2.0 * Math.PI - 1e-12;
            if (closed)
                absSweep = 2.0 * Math.PI;
            double dir = sweepAngleRadians >= 0.0 ? 1.0 : -1.0;

            Vector3d u = SafeNormalize(xAxis, out double xLen);
            if (!(xLen > 0.0))
                throw new ArgumentException("xAxis must have non-zero length.", nameof(xAxis));
            Vector3d yUnit = SafeNormalize(yAxis, out double yLen);
            if (!(yLen > 0.0))
                throw new ArgumentException("yAxis must have non-zero length.", nameof(yAxis));
            Vector3d yPerp = yUnit - yUnit.Dot(u) * u;
            Vector3d v = SafeNormalize(yPerp, out double vLen);
            if (!(vLen > 1e-12))
                throw new ArgumentException("xAxis and yAxis must not be collinear.", nameof(yAxis));

            int narcs;
            if (absSweep <= Math.PI * 0.5 + 1e-15) narcs = 1;
            else if (absSweep <= Math.PI + 1e-15) narcs = 2;
            else if (absSweep <= 1.5 * Math.PI + 1e-15) narcs = 3;
            else narcs = 4;

            double dtheta = absSweep / narcs;
            double wm = CoreMath.Cos(dtheta * 0.5);
            double rMid = radius / wm;
            if (!MathUtil.IsFinite(rMid))
                throw new ArgumentOutOfRangeException(nameof(radius), "Radius is too large to represent arc control points in double precision.");

            int nPts = 2 * narcs + 1;
            var pts = new Vector3d[nPts];
            var w = new double[nPts];

            for (int i = 0; i <= narcs; ++i) {
                double ang = (closed && i == narcs) ? startAngleRadians : startAngleRadians + dir * (i * dtheta);
                double c = CoreMath.Cos(ang);
                double s = CoreMath.Sin(ang);
                Vector3d p = center + (radius * c) * u + (radius * s) * v;
                pts[2 * i] = p;
                w[2 * i] = 1.0;

                if (i < narcs) {
                    double midAng = startAngleRadians + dir * ((i + 0.5) * dtheta);
                    double cm = CoreMath.Cos(midAng);
                    double sm = CoreMath.Sin(midAng);
                    pts[2 * i + 1] = center + (rMid * cm) * u + (rMid * sm) * v;
                    w[2 * i + 1] = wm;
                }
            }
            if (closed)
                pts[nPts - 1] = pts[0];

            var knots = new double[nPts + 3];
            knots[0] = 0.0;
            knots[1] = 0.0;
            knots[2] = 0.0;
            for (int i = 1; i < narcs; ++i) {
                double kVal = (double)i / narcs;
                knots[2 * i + 1] = kVal;
                knots[2 * i + 2] = kVal;
            }
            knots[nPts] = 1.0;
            knots[nPts + 1] = 1.0;
            knots[nPts + 2] = 1.0;

            return new NURBSCurve3(2, pts, w, knots, isClosed: closed, isPeriodic: false);
        }

        /// <summary>
        /// Creates an exact rational full circle in the plane spanned by <paramref name="xAxis"/> and <paramref name="yAxis"/>.
        /// </summary>
        public static NURBSCurve3 CreateCircle(Vector3d center, Vector3d xAxis, Vector3d yAxis, double radius)
        {
            return CreateCircularArc(center, xAxis, yAxis, radius, 0.0, 2.0 * Math.PI);
        }

        /// <summary>
        /// Creates an exact rational full circle centered at <paramref name="center"/> orthogonal to <paramref name="normal"/>.
        /// </summary>
        public static NURBSCurve3 CreateCircle(Vector3d center, Vector3d normal, double radius)
        {
            if (!normal.IsFinite) throw new ArgumentException("Normal must be finite.", nameof(normal));
            Vector3d n = SafeNormalize(normal, out double nLen);
            if (!(nLen > 0.0)) throw new ArgumentException("Normal must have non-zero length.", nameof(normal));
            BuildOrthonormalBasis(n, out Vector3d u, out Vector3d v);
            return CreateCircularArc(center, u, v, radius, 0.0, 2.0 * Math.PI);
        }

        void RebuildCache()
        {
            int count = controlPoints.Length;
            origin = controlPoints[0];

            bool allFiniteDiff = true;
            double maxShift = 0.0;
            for (int i = 0; i < count; ++i) {
                Vector3d d = controlPoints[i] - origin;
                if (!d.IsFinite) {
                    allFiniteDiff = false;
                    break;
                }
                double m = MaxAbsComponent(d);
                if (m > maxShift) maxShift = m;
            }

            relPoints = new Vector3d[count];
            if (allFiniteDiff) {
                shiftExp = maxShift > 0.0 ? GetBinaryExponent(maxShift) : 0;
                for (int i = 0; i < count; ++i) {
                    Vector3d d = controlPoints[i] - origin;
                    relPoints[i] = shiftExp == 0 ? d : ScaleVec(d, -shiftExp);
                }
            } else {
                // Extreme coordinates near +/-double.MaxValue: scale before subtracting origin.
                double maxCoord = 0.0;
                for (int i = 0; i < count; ++i) {
                    double m = MaxAbsComponent(controlPoints[i]);
                    if (m > maxCoord) maxCoord = m;
                }
                int coordExp = maxCoord > 0.0 ? GetBinaryExponent(maxCoord) : 0;
                Vector3d oScaled = ScaleVec(origin, -coordExp);
                double maxRel = 0.0;
                for (int i = 0; i < count; ++i) {
                    Vector3d d = ScaleVec(controlPoints[i], -coordExp) - oScaled;
                    relPoints[i] = d;
                    double m = MaxAbsComponent(d);
                    if (m > maxRel) maxRel = m;
                }
                int de = maxRel > 0.0 ? GetBinaryExponent(maxRel) : 0;
                shiftExp = coordExp + de;
                if (de != 0) {
                    for (int i = 0; i < count; ++i)
                        relPoints[i] = ScaleVec(relPoints[i], -de);
                }
            }

            domainMin = knots[degree];
            domainMax = knots[count];
            knotShift = domainMin;
            double rawLen = domainMax - domainMin;
            if (MathUtil.IsFinite(rawLen) && rawLen > 0.0) {
                domainLength = rawLen;
                knotExp = GetBinaryExponent(rawLen);
                relKnots = new double[knots.Length];
                for (int i = 0; i < knots.Length; ++i) {
                    double dk = knots[i] - knotShift;
                    relKnots[i] = MathUtil.IsFinite(dk)
                        ? CoreMath.Ldexp(dk, -knotExp)
                        : SafeSubScalarScaled(knots[i], knotShift, knotExp);
                }
                relDomainMax = relKnots[count];
            } else {
                // Extreme knot span overflowing double difference.
                double maxK = Math.Max(Math.Abs(domainMax), Math.Abs(domainMin));
                int ke = maxK > 0.0 ? GetBinaryExponent(maxK) : 0;
                double dScaled = CoreMath.Ldexp(domainMax, -ke) - CoreMath.Ldexp(domainMin, -ke);
                int de = GetBinaryExponent(dScaled);
                knotExp = ke + de;
                domainLength = double.PositiveInfinity;
                relKnots = new double[knots.Length];
                for (int i = 0; i < knots.Length; ++i)
                    relKnots[i] = SafeSubScalarScaled(knots[i], knotShift, knotExp);
                relDomainMax = relKnots[count];
            }

            var breaks = new List<double>();
            breaks.Add(0.0);
            for (int i = degree; i <= count; ++i) {
                double k = relKnots[i];
                if (k > breaks[breaks.Count - 1] && k < relDomainMax)
                    breaks.Add(k);
            }
            breaks.Add(relDomainMax);
            uniqueRelKnots = breaks.ToArray();

            lock (arcLengthLock) {
                spanArcOffsets = null;
                cachedArcLength = -1.0;
            }
        }

        double MapParameterToRel(double t, bool wrapEndToStart)
        {
            if (!MathUtil.IsFinite(t))
                throw new ArgumentOutOfRangeException(nameof(t), "Parameter t must be finite.");

            double uRel = MathUtil.IsFinite(t - knotShift)
                ? CoreMath.Ldexp(t - knotShift, -knotExp)
                : SafeSubScalarScaled(t, knotShift, knotExp);

            if (isPeriodic) {
                if (uRel < 0.0 || uRel > relDomainMax || (wrapEndToStart && uRel == relDomainMax)) {
                    double turns = Math.Floor(uRel / relDomainMax);
                    uRel -= turns * relDomainMax;
                    if (uRel < 0.0 || uRel >= relDomainMax)
                        uRel = 0.0;
                }
            } else {
                if (uRel < 0.0) uRel = 0.0;
                else if (uRel > relDomainMax) uRel = relDomainMax;
            }
            return uRel;
        }

        double MapOffsetToRel(double t)
        {
            if (!MathUtil.IsFinite(t))
                throw new ArgumentOutOfRangeException(nameof(t), "Parameter t must be finite.");

            double uRel = CoreMath.Ldexp(t, -knotExp);
            if (isPeriodic) {
                if (uRel < 0.0 || uRel >= relDomainMax) {
                    double turns = Math.Floor(uRel / relDomainMax);
                    uRel -= turns * relDomainMax;
                    if (uRel < 0.0 || uRel >= relDomainMax)
                        uRel = 0.0;
                }
            } else {
                if (uRel < 0.0) uRel = 0.0;
                else if (uRel > relDomainMax) uRel = relDomainMax;
            }
            return uRel;
        }

        double RelToWorldParameter(double uRel)
        {
            if (uRel <= 0.0) return domainMin;
            if (uRel >= relDomainMax) return isPeriodic ? domainMin : domainMax;
            double delta = CoreMath.Ldexp(uRel, knotExp);
            double res = knotShift + delta;
            if (!MathUtil.IsFinite(res)) {
                double mShift = Math.Abs(knotShift);
                int sExp = mShift > 0.0 ? GetBinaryExponent(mShift) : 0;
                int commonExp = Math.Max(sExp, knotExp);
                double sum = CoreMath.Ldexp(knotShift, -commonExp) + CoreMath.Ldexp(uRel, knotExp - commonExp);
                res = CoreMath.Ldexp(sum, commonExp);
            }
            if (res < domainMin) return domainMin;
            if (res > domainMax) return domainMax;
            return res;
        }

        Vector3d RelToWorldPoint(Vector3d pRel)
        {
            Vector3d delta = ScaleVec(pRel, shiftExp);
            Vector3d res = origin + delta;
            if (res.IsFinite) return res;
            // Handle opposite-sign cancellation near +/-double.MaxValue.
            double maxO = MaxAbsComponent(origin);
            int oExp = maxO > 0.0 ? GetBinaryExponent(maxO) : 0;
            int commonExp = Math.Max(oExp, shiftExp);
            Vector3d sum = ScaleVec(origin, -commonExp) + ScaleVec(pRel, shiftExp - commonExp);
            return ScaleVec(sum, commonExp);
        }

        Vector3d RelToWorldDerivative(Vector3d dRel, int order)
        {
            return ScaleVec(dRel, shiftExp - order * knotExp);
        }

        /// <summary> Evaluates the curve position at parameter <paramref name="t"/>. </summary>
        public Vector3d Position(double t)
        {
            double uRel = MapParameterToRel(t, wrapEndToStart: true);
            EvaluateRel(uRel, 0, out Vector3d p, out _, out _, out _);
            return RelToWorldPoint(p);
        }

        /// <summary> Evaluates the first derivative dC/dt at parameter <paramref name="t"/>. </summary>
        public Vector3d Derivative1(double t)
        {
            double uRel = MapParameterToRel(t, wrapEndToStart: true);
            EvaluateRel(uRel, 1, out _, out Vector3d d1, out _, out _);
            return RelToWorldDerivative(d1, 1);
        }

        /// <summary> Evaluates the second derivative d2C/dt2 at parameter <paramref name="t"/>. </summary>
        public Vector3d Derivative2(double t)
        {
            double uRel = MapParameterToRel(t, wrapEndToStart: true);
            EvaluateRel(uRel, 2, out _, out _, out Vector3d d2, out _);
            return RelToWorldDerivative(d2, 2);
        }

        /// <summary> Evaluates the third derivative d3C/dt3 at parameter <paramref name="t"/>. </summary>
        public Vector3d Derivative3(double t)
        {
            double uRel = MapParameterToRel(t, wrapEndToStart: true);
            EvaluateRel(uRel, 3, out _, out _, out _, out Vector3d d3);
            return RelToWorldDerivative(d3, 3);
        }

        /// <summary> Evaluates the unit tangent vector at parameter <paramref name="t"/> (zero vector if stationary). </summary>
        public Vector3d Tangent(double t)
        {
            double uRel = MapParameterToRel(t, wrapEndToStart: true);
            EvaluateRel(uRel, 1, out _, out Vector3d d1, out _, out _);
            return SafeNormalize(d1, out _);
        }

        /// <summary> Evaluates the unsigned scalar curvature |C' x C''| / |C'|^3 at parameter <paramref name="t"/>. </summary>
        public double Curvature(double t)
        {
            double uRel = MapParameterToRel(t, wrapEndToStart: true);
            EvaluateRel(uRel, 2, out _, out Vector3d d1, out Vector3d d2, out _);
            double m1 = MaxAbsComponent(d1);
            double m2 = MaxAbsComponent(d2);
            if (!(m1 > 0.0) || !(m2 > 0.0)) return 0.0;
            int e1 = GetBinaryExponent(m1);
            int e2 = GetBinaryExponent(m2);
            Vector3d u1 = ScaleVec(d1, -e1);
            Vector3d u2 = ScaleVec(d2, -e2);
            double l1 = Math.Sqrt(u1.x * u1.x + u1.y * u1.y + u1.z * u1.z);
            Vector3d c = u1.Cross(u2);
            double lc = SafeLength(c);
            if (!(lc > 0.0) || !(l1 > 0.0)) return 0.0;
            // Units: |C' x C''| / |C'|^3 = (lc * 2^(e1+e2)) / (l1^3 * 2^(3*e1)) * 2^(-shiftExp)
            return CoreMath.Ldexp(lc / (l1 * l1 * l1), e2 - 2 * e1 - shiftExp);
        }

        /// <summary> Evaluates the signed torsion ((C' x C'') . C''') / |C' x C''|^2 at parameter <paramref name="t"/>. </summary>
        public double Torsion(double t)
        {
            double uRel = MapParameterToRel(t, wrapEndToStart: true);
            EvaluateRel(uRel, 3, out _, out Vector3d d1, out Vector3d d2, out Vector3d d3);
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
            double num = c.Dot(u3);
            return CoreMath.Ldexp(num / (lc * lc), e3 - e1 - e2 - shiftExp);
        }

        /// <summary>
        /// Evaluates curve position and derivatives up to <paramref name="order"/> (0..3) at relative parameter <paramref name="uRel"/>.
        /// Derivatives are in scaled coordinate space relative to <see cref="relKnots"/>.
        /// </summary>
        void EvaluateRel(double uRel, int order, out Vector3d p, out Vector3d d1, out Vector3d d2, out Vector3d d3)
        {
            int pDeg = degree;
            int span = FindSpan(uRel);
            int maxOrd = Math.Min(order, pDeg);

            double[,] ders = new double[order + 1, pDeg + 1];
            ComputeDersBasisFuns(span, uRel, pDeg, maxOrd, relKnots, ders);

            // Scale weights locally over the active non-zero basis functions on this span
            // (a global max weight would underflow small weights, e.g. [1e200, 1e-200, ...]).
            Vector3d a0 = Vector3d.Zero, a1 = Vector3d.Zero, a2 = Vector3d.Zero, a3 = Vector3d.Zero;
            double w0 = 0.0, w1 = 0.0, w2 = 0.0, w3 = 0.0;
            int first = span - pDeg;
            int localWExp = int.MinValue;
            for (int j = 0; j <= pDeg; ++j) {
                double bVal = ders[0, j];
                if (bVal > 0.0) {
                    int eTerm = GetBinaryExponent(bVal) + GetBinaryExponent(weights[first + j]);
                    if (eTerm > localWExp) localWExp = eTerm;
                }
            }
            if (localWExp == int.MinValue) {
                p = relPoints[first];
                d1 = Vector3d.Zero;
                d2 = Vector3d.Zero;
                d3 = Vector3d.Zero;
                return;
            }

            for (int j = 0; j <= pDeg; ++j) {
                int idx = first + j;
                double wOrig = weights[idx];
                int we = GetBinaryExponent(wOrig);
                double wMant = CoreMath.Ldexp(wOrig, -we);
                int expShift = we - localWExp;
                Vector3d pj = relPoints[idx];
                double b0 = SafeMulScaled(ders[0, j], wMant, expShift);
                a0 += b0 * pj;
                w0 += b0;
                if (order >= 1) {
                    double b1 = SafeMulScaled(ders[1, j], wMant, expShift);
                    a1 += b1 * pj;
                    w1 += b1;
                }
                if (order >= 2) {
                    double b2 = SafeMulScaled(ders[2, j], wMant, expShift);
                    a2 += b2 * pj;
                    w2 += b2;
                }
                if (order >= 3) {
                    double b3 = SafeMulScaled(ders[3, j], wMant, expShift);
                    a3 += b3 * pj;
                    w3 += b3;
                }
            }

            if (!(w0 > 0.0) || !MathUtil.IsFinite(w0))
                throw new InvalidOperationException("NURBS basis weight denominator vanished or overflowed.");

            double invW0 = 1.0 / w0;
            p = invW0 * a0;
            d1 = Vector3d.Zero;
            d2 = Vector3d.Zero;
            d3 = Vector3d.Zero;
            if (order >= 1)
                d1 = invW0 * (a1 - w1 * p);
            if (order >= 2)
                d2 = invW0 * (a2 - 2.0 * w1 * d1 - w2 * p);
            if (order >= 3)
                d3 = invW0 * (a3 - 3.0 * w1 * d2 - 3.0 * w2 * d1 - w3 * p);
        }

        static double SafeMulScaled(double d, double wMant, int expShift)
        {
            if (d == 0.0) return 0.0;
            int de = GetBinaryExponent(Math.Abs(d));
            return CoreMath.Ldexp(CoreMath.Ldexp(d, -de) * wMant, de + expShift);
        }

        int FindSpan(double uRel)
        {
            int pDeg = degree;
            int n = controlPoints.Length - 1;
            if (uRel >= relDomainMax) {
                int last = n;
                while (last > pDeg && relKnots[last] >= relDomainMax)
                    last--;
                return last;
            }
            if (uRel <= 0.0) {
                int first = pDeg;
                while (first < n && relKnots[first + 1] <= 0.0)
                    first++;
                return first;
            }
            int low = pDeg;
            int high = n + 1;
            while (low + 1 < high) {
                int mid = low + ((high - low) >> 1);
                if (uRel < relKnots[mid])
                    high = mid;
                else
                    low = mid;
            }
            return low;
        }

        // Piegl & Tiller, The NURBS Book, 2nd ed., Algorithm A2.3.
        static void ComputeDersBasisFuns(int span, double u, int p, int order, double[] knotArr, double[,] ders)
        {
            double[,] ndu = new double[p + 1, p + 1];
            double[] left = new double[p + 1];
            double[] right = new double[p + 1];
            double[,] a = new double[2, p + 1];

            ndu[0, 0] = 1.0;
            for (int j = 1; j <= p; ++j) {
                left[j] = u - knotArr[span + 1 - j];
                right[j] = knotArr[span + j] - u;
                double saved = 0.0;
                for (int r = 0; r < j; ++r) {
                    ndu[j, r] = right[r + 1] + left[j - r];
                    double denom = ndu[j, r];
                    double temp = denom == 0.0 ? 0.0 : ndu[r, j - 1] / denom;
                    ndu[r, j] = saved + right[r + 1] * temp;
                    saved = left[j - r] * temp;
                }
                ndu[j, j] = saved;
            }

            for (int j = 0; j <= p; ++j)
                ders[0, j] = ndu[j, p];

            if (order == 0)
                return;

            for (int r = 0; r <= p; ++r) {
                int s1 = 0, s2 = 1;
                a[0, 0] = 1.0;
                for (int k = 1; k <= order; ++k) {
                    double d = 0.0;
                    int rk = r - k;
                    int pk = p - k;
                    if (r >= k) {
                        double den = ndu[pk + 1, rk];
                        a[s2, 0] = den == 0.0 ? 0.0 : a[s1, 0] / den;
                        d = a[s2, 0] * ndu[rk, pk];
                    }
                    int j1 = rk >= -1 ? 1 : -rk;
                    int j2 = (r - 1 <= pk) ? k - 1 : p - r;
                    for (int j = j1; j <= j2; ++j) {
                        double den = ndu[pk + 1, rk + j];
                        a[s2, j] = den == 0.0 ? 0.0 : (a[s1, j] - a[s1, j - 1]) / den;
                        d += a[s2, j] * ndu[rk + j, pk];
                    }
                    if (r <= pk) {
                        double den = ndu[pk + 1, r];
                        a[s2, k] = den == 0.0 ? 0.0 : -a[s1, k - 1] / den;
                        d += a[s2, k] * ndu[r, pk];
                    }
                    ders[k, r] = d;
                    int tmp = s1; s1 = s2; s2 = tmp;
                }
            }

            double rfac = p;
            for (int k = 1; k <= order; ++k) {
                for (int j = 0; j <= p; ++j)
                    ders[k, j] *= rfac;
                rfac *= (p - k);
            }
        }

        /// <summary>
        /// Inserts knot <paramref name="t"/> <paramref name="times"/> times using Boehm's algorithm
        /// (Piegl and Tiller, Algorithm A5.1) in relative coordinates with exponent-tracked weights,
        /// returning a new geometrically identical <see cref="NURBSCurve3"/>.
        /// Inserting a knot into a periodic curve returns a curve with <see cref="IsPeriodic"/> = false
        /// and <see cref="IsClosed"/> = true over the same domain [<see cref="DomainMin"/>, <see cref="DomainMax"/>].
        /// </summary>
        public NURBSCurve3 InsertKnot(double t, int times = 1)
        {
            if (!MathUtil.IsFinite(t))
                throw new ArgumentOutOfRangeException(nameof(t), "Knot value must be finite.");
            if (times < 1)
                throw new ArgumentOutOfRangeException(nameof(times), "Insertion multiplicity must be at least 1.");
            if (t < domainMin || t > domainMax)
                throw new ArgumentOutOfRangeException(nameof(t), "Knot value must lie within [DomainMin, DomainMax].");
            if (isPeriodic && (t <= domainMin || t >= domainMax))
                throw new ArgumentOutOfRangeException(nameof(t), "Cannot insert a knot at the domain endpoints of a periodic curve.");

            int p = degree;
            int np = controlPoints.Length;
            int n = np - 1;

            int s = 0;
            for (int i = 0; i < knots.Length; ++i)
                if (knots[i] == t) s++;
            if (s + times > p)
                throw new ArgumentException($"Inserting knot {t} {times} time(s) exceeds maximum interior multiplicity {p} (current multiplicity {s}).", nameof(times));

            int k = p;
            for (int i = p; i <= n; ++i) {
                if (knots[i] <= t && t < knots[i + 1]) {
                    k = i;
                    break;
                }
            }
            if (!(knots[k] <= t && t < knots[k + 1]))
                throw new ArgumentOutOfRangeException(nameof(t), "Knot value does not lie in an interior span.");

            double uRel = MapParameterToRel(t, wrapEndToStart: false);

            int r = times;
            var newKnots = new double[knots.Length + r];
            for (int i = 0; i <= k; ++i) newKnots[i] = knots[i];
            for (int i = 1; i <= r; ++i) newKnots[k + i] = t;
            for (int i = k + 1; i < knots.Length; ++i) newKnots[i + r] = knots[i];

            var newPts = new Vector3d[np + r];
            var newW = new double[np + r];
            for (int i = 0; i <= k - p; ++i) {
                newPts[i] = controlPoints[i];
                newW[i] = weights[i];
            }
            for (int i = k - s; i <= n; ++i) {
                newPts[i + r] = controlPoints[i];
                newW[i + r] = weights[i];
            }

            // Keep active Boehm window in (relPoint, weightMantissa, weightExp) so extreme
            // weight ratios (e.g. [1e200, 1e-200]) and knot spans ([-1e308, 1e308]) never overflow/underflow.
            int rwLen = p - s + 1;
            var rwP = new Vector3d[rwLen];
            var rwWM = new double[rwLen];
            var rwWE = new int[rwLen];
            for (int i = 0; i < rwLen; ++i) {
                int src = k - p + i;
                rwP[i] = relPoints[src];
                double wi = weights[src];
                int we = GetBinaryExponent(wi);
                rwWM[i] = CoreMath.Ldexp(wi, -we);
                rwWE[i] = we;
            }

            int L = 0;
            for (int j = 1; j <= r; ++j) {
                L = k - p + j;
                for (int i = 0; i <= p - j - s; ++i) {
                    double denom = relKnots[i + k + 1] - relKnots[L + i];
                    double alpha = (uRel - relKnots[L + i]) / denom;
                    BlendWeightedPoint(
                        rwP[i], rwWM[i], rwWE[i],
                        rwP[i + 1], rwWM[i + 1], rwWE[i + 1],
                        alpha,
                        out rwP[i], out rwWM[i], out rwWE[i]);
                }
                newPts[L] = RelToWorldPoint(rwP[0]);
                newW[L] = CoreMath.Ldexp(rwWM[0], rwWE[0]);
                int endDst = k + r - j - s;
                int endSrc = p - j - s;
                newPts[endDst] = RelToWorldPoint(rwP[endSrc]);
                newW[endDst] = CoreMath.Ldexp(rwWM[endSrc], rwWE[endSrc]);
            }
            for (int i = L + 1; i < k - s; ++i) {
                newPts[i] = RelToWorldPoint(rwP[i - L]);
                newW[i] = CoreMath.Ldexp(rwWM[i - L], rwWE[i - L]);
            }

            return new NURBSCurve3(p, newPts, newW, newKnots, isClosed: isClosed, isPeriodic: false);
        }

        static void BlendWeightedPoint(
            Vector3d p0, double w0M, int w0E,
            Vector3d p1, double w1M, int w1E,
            double alpha,
            out Vector3d pOut, out double wMantOut, out int wExpOut)
        {
            double omAlpha = 1.0 - alpha;
            double a0 = omAlpha * w0M;
            double a1 = alpha * w1M;
            int e0 = w0E;
            int e1 = w1E;
            if (a0 > 0.0) { int d0 = GetBinaryExponent(a0); a0 = CoreMath.Ldexp(a0, -d0); e0 += d0; }
            if (a1 > 0.0) { int d1 = GetBinaryExponent(a1); a1 = CoreMath.Ldexp(a1, -d1); e1 += d1; }
            if (!(a0 > 0.0)) { pOut = p1; wMantOut = a1; wExpOut = e1; return; }
            if (!(a1 > 0.0)) { pOut = p0; wMantOut = a0; wExpOut = e0; return; }

            int maxE = Math.Max(e0, e1);
            double s0 = CoreMath.Ldexp(a0, e0 - maxE);
            double s1 = CoreMath.Ldexp(a1, e1 - maxE);
            double wSum = s0 + s1;
            pOut = (s0 / wSum) * p0 + (s1 / wSum) * p1;
            int se = GetBinaryExponent(wSum);
            wMantOut = CoreMath.Ldexp(wSum, -se);
            wExpOut = maxE + se;
        }

        /// <summary>
        /// Uniformly samples <paramref name="sampleCount"/> points over [<see cref="DomainMin"/>, <see cref="DomainMax"/>].
        /// </summary>
        public PolyLine3d SampleUniform(int sampleCount)
        {
            if (sampleCount < 2 || sampleCount > MaxUniformSamples)
                throw new ArgumentOutOfRangeException(nameof(sampleCount), $"sampleCount must be in [2, {MaxUniformSamples}].");

            var line = new PolyLine3d();
            int last = sampleCount - 1;
            for (int i = 0; i < sampleCount; ++i) {
                double uRel = (i == last) ? relDomainMax : (relDomainMax * i) / last;
                if (isPeriodic && i == last)
                    uRel = 0.0;
                EvaluateRel(uRel, 0, out Vector3d p, out _, out _, out _);
                line.AppendVertex(RelToWorldPoint(p));
            }
            return line;
        }

        /// <summary>
        /// Adaptively tessellates the curve into a <see cref="PolyLine3d"/> satisfying chord-distance and
        /// tangent-angle error bounds (capped at <paramref name="maxSamples"/> vertices).
        /// </summary>
        public PolyLine3d SampleAdaptive(double maxChordError, double maxAngleDegrees = 15.0, int maxSamples = MaxUniformSamples)
        {
            if (!(maxChordError > 0.0) || !MathUtil.IsFinite(maxChordError))
                throw new ArgumentOutOfRangeException(nameof(maxChordError), "maxChordError must be strictly positive and finite.");
            if (!(maxAngleDegrees > 0.0) || maxAngleDegrees > 180.0 || !MathUtil.IsFinite(maxAngleDegrees))
                throw new ArgumentOutOfRangeException(nameof(maxAngleDegrees), "maxAngleDegrees must be in (0, 180].");
            if (maxSamples < 2 || maxSamples > MaxUniformSamples)
                throw new ArgumentOutOfRangeException(nameof(maxSamples), $"maxSamples must be in [2, {MaxUniformSamples}].");

            double relChordTol = CoreMath.Ldexp(maxChordError, -shiftExp);
            double cosTol = CoreMath.Cos(maxAngleDegrees * MathUtil.Deg2Rad);

            double[] breaks = uniqueRelKnots;
            var line = new PolyLine3d();
            if (breaks.Length >= maxSamples) {
                int last = maxSamples - 1;
                for (int i = 0; i < maxSamples; ++i) {
                    int idx = (int)(((long)i * (breaks.Length - 1)) / last);
                    double uRel = (isPeriodic && i == last) ? 0.0 : breaks[idx];
                    EvaluateRel(uRel, 0, out Vector3d p, out _, out _, out _);
                    line.AppendVertex(RelToWorldPoint(p));
                }
                return line;
            }

            EvaluateRel(0.0, 1, out Vector3d pFirst, out _, out _, out _);
            line.AppendVertex(RelToWorldPoint(pFirst));

            var stack = new Stack<AdaptiveSpan>();
            for (int i = breaks.Length - 2; i >= 0; --i) {
                double u0 = breaks[i];
                double u1 = breaks[i + 1];
                EvaluateRel(u0, 1, out Vector3d p0, out Vector3d d0, out _, out _);
                bool wrapEnd = isPeriodic && i == breaks.Length - 2;
                EvaluateRel(wrapEnd ? 0.0 : u1, 1, out Vector3d p1, out Vector3d d1, out _, out _);
                stack.Push(new AdaptiveSpan(u0, u1, p0, SafeNormalize(d0, out _), p1, SafeNormalize(d1, out _), 0));
            }

            int emitted = 1;
            while (stack.Count > 0) {
                AdaptiveSpan span = stack.Pop();
                bool canSplit = span.Depth < MaxAdaptiveDepth && ((long)emitted + stack.Count + 1L) < maxSamples;
                double um = 0.5 * (span.U0 + span.U1);
                bool split = false;
                Vector3d pm = Vector3d.Zero;
                Vector3d tm = Vector3d.Zero;

                if (canSplit && um > span.U0 && um < span.U1) {
                    EvaluateRel(um, 1, out pm, out Vector3d dm, out _, out _);
                    tm = SafeNormalize(dm, out _);

                    bool angleFail = false;
                    if (span.T0 != Vector3d.Zero && span.T1 != Vector3d.Zero && span.T0.Dot(span.T1) < cosTol)
                        angleFail = true;
                    else if (tm != Vector3d.Zero &&
                             ((span.T0 != Vector3d.Zero && span.T0.Dot(tm) < cosTol) ||
                              (span.T1 != Vector3d.Zero && tm.Dot(span.T1) < cosTol)))
                        angleFail = true;

                    if (angleFail) {
                        split = true;
                    } else if (PointToSegmentDistance(pm, span.P0, span.P1) > relChordTol) {
                        split = true;
                    } else {
                        double uq1 = 0.5 * (span.U0 + um);
                        double uq3 = 0.5 * (um + span.U1);
                        EvaluateRel(uq1, 0, out Vector3d pq1, out _, out _, out _);
                        EvaluateRel(uq3, 0, out Vector3d pq3, out _, out _, out _);
                        if (PointToSegmentDistance(pq1, span.P0, span.P1) > relChordTol ||
                            PointToSegmentDistance(pq3, span.P0, span.P1) > relChordTol)
                            split = true;
                    }
                }

                if (split) {
                    stack.Push(new AdaptiveSpan(um, span.U1, pm, tm, span.P1, span.T1, span.Depth + 1));
                    stack.Push(new AdaptiveSpan(span.U0, um, span.P0, span.T0, pm, tm, span.Depth + 1));
                } else {
                    line.AppendVertex(RelToWorldPoint(span.P1));
                    emitted++;
                }
            }

            return line;
        }

        readonly struct AdaptiveSpan
        {
            public readonly double U0, U1;
            public readonly Vector3d P0, T0, P1, T1;
            public readonly int Depth;
            public AdaptiveSpan(double u0, double u1, Vector3d p0, Vector3d t0, Vector3d p1, Vector3d t1, int depth)
            {
                U0 = u0; U1 = u1; P0 = p0; T0 = t0; P1 = p1; T1 = t1; Depth = depth;
            }
        }

        /// <summary>
        /// Finds the curve parameter closest to <paramref name="query"/> using deterministic coarse span sampling
        /// followed by safeguarded Newton-Raphson refinement.
        /// </summary>
        public double ClosestParameter(
            Vector3d query,
            int initialSamplesPerSpan = 16,
            double tolerance = 1e-12,
            int maxIterations = 64)
        {
            if (!query.IsFinite)
                throw new ArgumentException("Query point must be finite.", nameof(query));
            if (initialSamplesPerSpan < 2)
                throw new ArgumentOutOfRangeException(nameof(initialSamplesPerSpan), "initialSamplesPerSpan must be at least 2.");
            if (!(tolerance > 0.0) || !MathUtil.IsFinite(tolerance))
                throw new ArgumentOutOfRangeException(nameof(tolerance), "tolerance must be strictly positive and finite.");
            if (maxIterations < 1)
                throw new ArgumentOutOfRangeException(nameof(maxIterations), "maxIterations must be at least 1.");

            Vector3d qDiff = query - origin;
            Vector3d qRel;
            int qExtraExp = 0;
            if (qDiff.IsFinite) {
                qRel = ScaleVec(qDiff, -shiftExp);
            } else {
                // Query is far relative to double.MaxValue: express difference in scaled coordinates.
                double maxQ = MaxAbsComponent(query);
                double maxO = MaxAbsComponent(origin);
                int e = GetBinaryExponent(Math.Max(maxQ, maxO));
                qRel = ScaleVec(query, -e) - ScaleVec(origin, -e);
                qExtraExp = e - shiftExp;
            }

            double[] breaks = uniqueRelKnots;
            int spanCount = breaks.Length - 1;
            var samples = new List<(double u, double dist)>();
            double bestDist = double.PositiveInfinity;
            double bestU = 0.0;

            if (spanCount >= MaxUniformSamples) {
                // Stride across knot breakpoints so coarse evaluations stay strictly <= MaxUniformSamples.
                int last = MaxUniformSamples - 1;
                for (int i = 0; i < MaxUniformSamples; ++i) {
                    int idx = (int)(((long)i * spanCount) / last);
                    double u = breaks[idx];
                    double evalU = (isPeriodic && i == last) ? 0.0 : u;
                    double d = QueryDistanceScaled(evalU, qRel, qExtraExp);
                    if (d < bestDist) { bestDist = d; bestU = evalU; }
                    samples.Add((u, d));
                }
            } else {
                long totalSamples = (long)spanCount * initialSamplesPerSpan + 1L;
                if (totalSamples > MaxUniformSamples)
                    initialSamplesPerSpan = Math.Max(2, (MaxUniformSamples - 1) / Math.Max(1, spanCount));
                // Still keep strictly <= MaxUniformSamples if spanCount > (MaxUniformSamples - 1) / 2.
                if ((long)spanCount * initialSamplesPerSpan + 1L > MaxUniformSamples) {
                    int last = MaxUniformSamples - 1;
                    for (int i = 0; i < MaxUniformSamples; ++i) {
                        int idx = (int)(((long)i * spanCount) / last);
                        double u = breaks[idx];
                        double evalU = (isPeriodic && i == last) ? 0.0 : u;
                        double d = QueryDistanceScaled(evalU, qRel, qExtraExp);
                        if (d < bestDist) { bestDist = d; bestU = evalU; }
                        samples.Add((u, d));
                    }
                } else {
                    for (int si = 0; si < spanCount; ++si) {
                        double a = breaks[si];
                        double b = breaks[si + 1];
                        double step = (b - a) / initialSamplesPerSpan;
                        for (int j = 0; j < initialSamplesPerSpan; ++j) {
                            double u = (j == 0) ? a : a + j * step;
                            double d = QueryDistanceScaled(u, qRel, qExtraExp);
                            if (d < bestDist) { bestDist = d; bestU = u; }
                            samples.Add((u, d));
                        }
                    }
                    double dEnd = QueryDistanceScaled(isPeriodic ? 0.0 : relDomainMax, qRel, qExtraExp);
                    if (dEnd < bestDist) { bestDist = dEnd; bestU = isPeriodic ? 0.0 : relDomainMax; }
                    if (!isPeriodic)
                        samples.Add((relDomainMax, dEnd));
                }
            }

            // Prefer distinct discrete local minima (global best first) so a single broad valley
            // cannot consume all Newton seeds.
            int nS = samples.Count;
            var localMinima = new List<(double u, double dist)>();
            for (int i = 0; i < nS; ++i) {
                double dCur = samples[i].dist;
                double dPrev = i > 0 ? samples[i - 1].dist : (isPeriodic ? samples[nS - 1].dist : double.PositiveInfinity);
                double dNext = i < nS - 1 ? samples[i + 1].dist : (isPeriodic ? samples[0].dist : double.PositiveInfinity);
                if (dCur <= dPrev && dCur <= dNext)
                    localMinima.Add(samples[i]);
            }
            if (localMinima.Count == 0)
                localMinima.Add((bestU, bestDist));

            localMinima.Sort((x, y) => {
                int c = x.dist.CompareTo(y.dist);
                return c != 0 ? c : x.u.CompareTo(y.u);
            });
            int maxSeeds = Math.Min(4, localMinima.Count);
            double refinedBestU = bestU;
            double refinedBestD = bestDist;

            for (int ci = 0; ci < maxSeeds; ++ci) {
                double seedU = localMinima[ci].u;
                double dSeed = RefineClosestNewton(seedU, qRel, qExtraExp, tolerance, maxIterations, out double uOut);
                if (dSeed < refinedBestD) {
                    refinedBestD = dSeed;
                    refinedBestU = uOut;
                }
            }

            // Explicit endpoint check for non-periodic curves.
            if (!isPeriodic) {
                double d0 = QueryDistanceScaled(0.0, qRel, qExtraExp);
                if (d0 < refinedBestD) { refinedBestD = d0; refinedBestU = 0.0; }
                double d1 = QueryDistanceScaled(relDomainMax, qRel, qExtraExp);
                if (d1 < refinedBestD) { refinedBestD = d1; refinedBestU = relDomainMax; }
            } else if (refinedBestU >= relDomainMax) {
                refinedBestU = 0.0;
            }

            return RelToWorldParameter(refinedBestU);
        }

        /// <summary> Returns the closest point on the curve to <paramref name="query"/>. </summary>
        public Vector3d ClosestPoint(
            Vector3d query,
            int initialSamplesPerSpan = 16,
            double tolerance = 1e-12,
            int maxIterations = 64)
        {
            double t = ClosestParameter(query, initialSamplesPerSpan, tolerance, maxIterations);
            return Position(t);
        }

        double QueryDistanceScaled(double uRel, Vector3d qRel, int qExtraExp)
        {
            EvaluateRel(uRel, 0, out Vector3d p, out _, out _, out _);
            if (qExtraExp == 0)
                return SafeLength(p - qRel);
            Vector3d pScaled = ScaleVec(p, -qExtraExp);
            return SafeLength(pScaled - qRel);
        }

        double NormalizedOrthogonality(double uRel, Vector3d qRel, int qExtraExp)
        {
            EvaluateRel(uRel, 1, out Vector3d p, out Vector3d d1, out _, out _);
            Vector3d diff = (qExtraExp == 0) ? (p - qRel) : (ScaleVec(p, -qExtraExp) - qRel);
            double mDiff = MaxAbsComponent(diff);
            double m1 = MaxAbsComponent(d1);
            if (!(mDiff > 0.0) || !(m1 > 0.0)) return 0.0;
            Vector3d diffU = ScaleVec(diff, -GetBinaryExponent(mDiff));
            Vector3d d1U = ScaleVec(d1, -GetBinaryExponent(m1));
            double lDiff = SafeLength(diffU);
            double l1 = SafeLength(d1U);
            return Math.Abs(diffU.Dot(d1U)) / (lDiff * l1);
        }

        double RefineClosestNewton(double uStart, Vector3d qRel, int qExtraExp, double tol, int maxIter, out double uBest)
        {
            double u = uStart;
            uBest = uStart;
            double dBest = QueryDistanceScaled(u, qRel, qExtraExp);
            double uTol = tol * relDomainMax;

            for (int iter = 0; iter < maxIter; ++iter) {
                EvaluateRel(u, 2, out Vector3d p, out Vector3d d1, out Vector3d d2, out _);
                Vector3d diff = (qExtraExp == 0) ? (p - qRel) : (ScaleVec(p, -qExtraExp) - qRel);
                int diffExp = qExtraExp;

                double mDiff = MaxAbsComponent(diff);
                if (!(mDiff > 0.0)) {
                    uBest = u;
                    return 0.0;
                }
                double m1 = MaxAbsComponent(d1);
                if (!(m1 > 0.0))
                    break;

                int eD = GetBinaryExponent(mDiff) + diffExp;
                int e1 = GetBinaryExponent(m1);
                Vector3d diffU = ScaleVec(diff, -GetBinaryExponent(mDiff));
                Vector3d d1U = ScaleVec(d1, -e1);

                double lDiff = SafeLength(diffU);
                double l1 = SafeLength(d1U);
                double fUnit = diffU.Dot(d1U);
                double fAbsUnit = Math.Abs(fUnit) / (lDiff * l1);

                if (fAbsUnit <= tol) {
                    uBest = u;
                    return SafeLength(diff);
                }

                // Compute f' = d1.d1 + diff.d2 using common exponent to prevent overflow/underflow.
                double m2 = MaxAbsComponent(d2);
                double denUnit;
                int mExp;
                if (m2 > 0.0) {
                    int e2 = GetBinaryExponent(m2);
                    Vector3d d2U = ScaleVec(d2, -e2);
                    int expA = 2 * e1;
                    int expB = eD + e2;
                    mExp = Math.Max(expA, expB);
                    denUnit = CoreMath.Ldexp(d1U.Dot(d1U), expA - mExp) + CoreMath.Ldexp(diffU.Dot(d2U), expB - mExp);
                } else {
                    mExp = 2 * e1;
                    denUnit = d1U.Dot(d1U);
                }

                double du;
                if (denUnit > 0.0 && MathUtil.IsFinite(denUnit)) {
                    du = -CoreMath.Ldexp(fUnit / denUnit, (eD + e1) - mExp);
                } else {
                    // Fallback negative gradient step bounded to a fraction of the domain.
                    double stepMag = Math.Min(0.05 * relDomainMax, uTol * 1024.0 + 1e-3 * relDomainMax);
                    du = fUnit > 0.0 ? -stepMag : stepMag;
                }

                if (!MathUtil.IsFinite(du) || Math.Abs(du) > 0.5 * relDomainMax) {
                    double sign = du >= 0.0 ? 1.0 : -1.0;
                    du = sign * 0.25 * relDomainMax;
                }

                // Backtracking line search: accept strict distance decrease, or strict orthogonality
                // decrease within floating-point noise of dBest (near a minimum, d varies as O(du^2)
                // while f varies linearly as O(du), so distance-only checks stall near sqrt(eps)).
                bool accepted = false;
                double stepScale = 1.0;
                for (int ls = 0; ls < 20; ++ls) {
                    double cand = u + stepScale * du;
                    if (isPeriodic) {
                        double turns = Math.Floor(cand / relDomainMax);
                        cand -= turns * relDomainMax;
                        if (cand < 0.0 || cand >= relDomainMax) cand = 0.0;
                    } else {
                        cand = MathUtil.Clamp(cand, 0.0, relDomainMax);
                    }

                    double dCand = QueryDistanceScaled(cand, qRel, qExtraExp);
                    bool accept = dCand < dBest;
                    if (!accept && dCand <= dBest * (1.0 + 1e-14)) {
                        double fCand = NormalizedOrthogonality(cand, qRel, qExtraExp);
                        if (fCand < fAbsUnit)
                            accept = true;
                    }
                    if (accept) {
                        double actualMove = Math.Abs(cand - u);
                        if (isPeriodic && actualMove > 0.5 * relDomainMax)
                            actualMove = relDomainMax - actualMove;
                        u = cand;
                        uBest = cand;
                        if (dCand < dBest) dBest = dCand;
                        accepted = true;
                        if (actualMove <= uTol)
                            return dBest;
                        break;
                    }
                    stepScale *= 0.5;
                }

                if (!accepted || Math.Abs(du) <= uTol)
                    break;
            }
            return dBest;
        }

        void EnsureArcLengthCache()
        {
            if (spanArcOffsets != null && cachedArcLength >= 0.0)
                return;
            lock (arcLengthLock) {
                if (spanArcOffsets != null && cachedArcLength >= 0.0)
                    return;
                double[] breaks = uniqueRelKnots;
                int spanCount = breaks.Length - 1;
                var offsets = new double[spanCount + 1];
                double sum = 0.0;
                for (int i = 0; i < spanCount; ++i) {
                    sum += IntegrateRelSpanLength(breaks[i], breaks[i + 1]);
                    offsets[i + 1] = sum;
                }
                spanArcOffsets = offsets;
                cachedArcLength = CoreMath.Ldexp(sum, shiftExp);
            }
        }

        const int MaxArcLengthDepth = 16;
        const int MaxArcLengthPanelsPerSpan = 4096;
        const double ArcLengthRelTol = 1e-11;

        // Adaptive 8-point Gauss-Legendre quadrature over [u0, u1]: halves a span until the two halves
        // agree with the whole panel, keeping accuracy on rational curves with sharp weight variations.
        double IntegrateRelSpanLength(double u0, double u1)
        {
            if (!(u1 > u0))
                return 0.0;
            double whole = IntegrateRelPanelGL8(u0, u1);
            int panelsLeft = MaxArcLengthPanelsPerSpan;
            return IntegrateRelAdaptive(u0, u1, whole, 0, ref panelsLeft);
        }

        double IntegrateRelAdaptive(double a, double b, double whole, int depth, ref int panelsLeft)
        {
            double mid = 0.5 * (a + b);
            if (depth >= MaxArcLengthDepth || panelsLeft <= 0 || !(mid > a && mid < b))
                return whole;
            panelsLeft -= 2;
            double left = IntegrateRelPanelGL8(a, mid);
            double right = IntegrateRelPanelGL8(mid, b);
            double sum = left + right;
            double scale = Math.Max(sum, whole);
            if (Math.Abs(sum - whole) <= ArcLengthRelTol * scale)
                return sum;
            return IntegrateRelAdaptive(a, mid, left, depth + 1, ref panelsLeft)
                 + IntegrateRelAdaptive(mid, b, right, depth + 1, ref panelsLeft);
        }

        double IntegrateRelPanelGL8(double u0, double u1)
        {
            double mid = 0.5 * (u0 + u1);
            double half = 0.5 * (u1 - u0);
            double sum = 0.0;
            for (int i = 0; i < GlNodes.Length; ++i) {
                EvaluateRel(mid + half * GlNodes[i], 1, out _, out Vector3d d1, out _, out _);
                sum += GlWeights[i] * SafeLength(d1);
            }
            return half * sum;
        }

        /// <inheritdoc />
        public Vector3d SampleT(double t)
        {
            double uRel = MapOffsetToRel(t);
            EvaluateRel(uRel, 0, out Vector3d p, out _, out _, out _);
            return RelToWorldPoint(p);
        }

        /// <inheritdoc />
        public Vector3d TangentT(double t)
        {
            double uRel = MapOffsetToRel(t);
            EvaluateRel(uRel, 1, out _, out Vector3d d1, out _, out _);
            return SafeNormalize(d1, out _);
        }

        /// <inheritdoc />
        public Vector3d SampleArcLength(double a)
        {
            EnsureArcLengthCache();
            if (!MathUtil.IsFinite(a))
                throw new ArgumentOutOfRangeException(nameof(a), "Arc length must be finite.");
            if (cachedArcLength <= 0.0)
                return controlPoints[0];

            double relA = CoreMath.Ldexp(a, -shiftExp);
            double[] offsets = spanArcOffsets!;
            double totalRel = offsets[offsets.Length - 1];
            if (isPeriodic) {
                relA -= Math.Floor(relA / totalRel) * totalRel;
                if (relA < 0.0 || relA >= totalRel) relA = 0.0;
            } else {
                relA = MathUtil.Clamp(relA, 0.0, totalRel);
            }

            double[] breaks = uniqueRelKnots;
            int loIdx = 0;
            int hiIdx = offsets.Length - 1;
            while (loIdx + 1 < hiIdx) {
                int midIdx = loIdx + ((hiIdx - loIdx) >> 1);
                if (offsets[midIdx] <= relA) loIdx = midIdx;
                else hiIdx = midIdx;
            }

            double u0 = breaks[loIdx];
            double u1 = breaks[loIdx + 1];
            double targetInSpan = relA - offsets[loIdx];
            double lo = u0, hi = u1;
            double sLo = 0.0;
            for (int iter = 0; iter < 52; ++iter) {
                double mid = 0.5 * (lo + hi);
                if (mid == lo || mid == hi) break;
                double sMid = sLo + IntegrateRelSpanLength(lo, mid);
                if (sMid < targetInSpan) {
                    lo = mid;
                    sLo = sMid;
                } else {
                    hi = mid;
                }
            }
            EvaluateRel(0.5 * (lo + hi), 0, out Vector3d p, out _, out _, out _);
            return RelToWorldPoint(p);
        }

        /// <inheritdoc />
        public void Reverse()
        {
            int np = controlPoints.Length;
            var newPts = new Vector3d[np];
            var newW = new double[np];
            for (int i = 0; i < np; ++i) {
                newPts[i] = controlPoints[np - 1 - i];
                newW[i] = weights[np - 1 - i];
            }

            int m = knots.Length;
            var newKnots = new double[m];
            bool domainDiffFinite = MathUtil.IsFinite(domainMax - domainMin);
            double maxDom = Math.Max(Math.Abs(domainMin), Math.Abs(domainMax));
            int ke = maxDom > 0.0 ? GetBinaryExponent(maxDom) : 0;
            double dMinS = CoreMath.Ldexp(domainMin, -ke);
            double dMaxS = CoreMath.Ldexp(domainMax, -ke);

            for (int k = 0; k < m; ++k) {
                double src = knots[m - 1 - k];
                double val;
                if (domainDiffFinite) {
                    val = domainMax - (src - domainMin);
                    if (!MathUtil.IsFinite(val))
                        val = CoreMath.Ldexp((dMinS + dMaxS) - CoreMath.Ldexp(src, -ke), ke);
                } else {
                    // Extreme knot spans (e.g. [-1e308, 1e308]) overflow domainMax - (src - domainMin).
                    val = CoreMath.Ldexp((dMinS + dMaxS) - CoreMath.Ldexp(src, -ke), ke);
                }
                if (!MathUtil.IsFinite(val))
                    throw new InvalidOperationException("Reversed knot value overflowed double precision.");
                if (k > 0 && val < newKnots[k - 1])
                    val = newKnots[k - 1];
                newKnots[k] = val;
            }

            controlPoints = newPts;
            weights = newW;
            knots = newKnots;
            ControlPoints = new ReadOnlyCollection<Vector3d>(controlPoints);
            Weights = new ReadOnlyCollection<double>(weights);
            Knots = new ReadOnlyCollection<double>(knots);
            RebuildCache();
        }

        /// <summary> Returns a new <see cref="NURBSCurve3"/> tracing the same geometry in reverse. </summary>
        public NURBSCurve3 Reversed()
        {
            var copy = (NURBSCurve3)Clone();
            copy.Reverse();
            return copy;
        }

        /// <inheritdoc />
        public IParametricCurve3d Clone()
        {
            return new NURBSCurve3(
                degree,
                (Vector3d[])controlPoints.Clone(),
                (double[])weights.Clone(),
                (double[])knots.Clone(),
                isClosed,
                isPeriodic);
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

        static double MaxAbsComponent(Vector3d v)
        {
            return Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
        }

        static Vector3d ScaleVec(Vector3d v, int exp)
        {
            if (exp == 0) return v;
            return new Vector3d(CoreMath.Ldexp(v.x, exp), CoreMath.Ldexp(v.y, exp), CoreMath.Ldexp(v.z, exp));
        }

        static double SafeSubScalarScaled(double a, double b, int targetExp)
        {
            double maxVal = Math.Max(Math.Abs(a), Math.Abs(b));
            if (!(maxVal > 0.0)) return 0.0;
            int e = GetBinaryExponent(maxVal);
            double d = CoreMath.Ldexp(a, -e) - CoreMath.Ldexp(b, -e);
            return CoreMath.Ldexp(d, e - targetExp);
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

        static void BuildOrthonormalBasis(Vector3d n, out Vector3d u, out Vector3d v)
        {
            double ax = Math.Abs(n.x), ay = Math.Abs(n.y), az = Math.Abs(n.z);
            Vector3d refAxis;
            if (ax <= ay && ax <= az) refAxis = Vector3d.AxisX;
            else if (ay <= az) refAxis = Vector3d.AxisY;
            else refAxis = Vector3d.AxisZ;
            u = SafeNormalize(refAxis.Cross(n), out _);
            v = SafeNormalize(n.Cross(u), out _);
        }
    }
}
