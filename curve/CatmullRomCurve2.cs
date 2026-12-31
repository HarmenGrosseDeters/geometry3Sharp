// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#nullable enable

using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using g3.CoreMathPort;

namespace g3
{
    /// <summary>
    /// Knot parameterization mode for <see cref="CatmullRomCurve2"/>.
    /// </summary>
    public enum CatmullRomType
    {
        /// <summary> Uniform knot spacing (<c>dt = 1</c>). Can overshoot or form cusps on unevenly spaced control points. </summary>
        Uniform = 0,
        /// <summary> Centripetal knot spacing (<c>dt = sqrt(|P_{i+1} - P_i|)</c>, alpha = 0.5). Guaranteed cusp- and self-intersection-free per segment. </summary>
        Centripetal = 1,
        /// <summary> Chordal knot spacing (<c>dt = |P_{i+1} - P_i|</c>, alpha = 1.0). Follows chord lengths closely. </summary>
        Chordal = 2
    }

    /// <summary>
    /// Open or closed 2D Catmull-Rom interpolating spline evaluated via the exact Barry-Goldman pyramidal algorithm,
    /// with analytic first/second derivatives, curvature, and curvature-adaptive midpoint sampling.
    /// <para>
    /// Parameters <c>t</c> outside <c>[0, 1]</c> are clamped to <c>[0, 1]</c>.
    /// </para>
    /// </summary>
    public sealed class CatmullRomCurve2
    {
        /// <summary> Maximum total output samples allowed in <see cref="SampleUniform"/> and default cap for <see cref="SampleAdaptive"/>. </summary>
        public const int MaxDefaultAdaptiveSamples = 1_000_000;

        /// <summary> Maximum total output samples allowed in <see cref="SampleUniform"/>. </summary>
        public const int MaxUniformOutputSamples = 10_000_000;

        readonly Vector2d[] _pts;
        readonly bool _closed;
        readonly CatmullRomType _type;

        /// <summary> Read-only view of the curve's control points. </summary>
        public IReadOnlyList<Vector2d> ControlPoints { get; }

        /// <summary> True if the curve forms a closed loop connecting the last control point back to the first. </summary>
        public bool Closed => _closed;

        /// <summary> Knot parameterization mode. </summary>
        public CatmullRomType CurveType => _type;

        /// <summary> Number of spline segments (<c>ControlPoints.Count</c> when closed, <c>ControlPoints.Count - 1</c> when open). </summary>
        public int SegmentCount => _closed ? _pts.Length : _pts.Length - 1;

        /// <summary>
        /// Constructs a 2D Catmull-Rom spline interpolating <paramref name="controlPoints"/>.
        /// </summary>
        /// <param name="controlPoints">Control points (at least 2 for open curves, at least 3 for closed curves; all finite with no consecutive coincident points).</param>
        /// <param name="closed">True for a closed loop, false for an open curve with reflected phantom endpoints.</param>
        /// <param name="type">Knot parameterization (<see cref="CatmullRomType.Centripetal"/> by default).</param>
        /// <exception cref="ArgumentNullException"><paramref name="controlPoints"/> is null.</exception>
        /// <exception cref="ArgumentException">Control points are too few, non-finite, contain consecutive coincident points, or <paramref name="type"/> is invalid.</exception>
        public CatmullRomCurve2(
            IReadOnlyList<Vector2d> controlPoints,
            bool closed = false,
            CatmullRomType type = CatmullRomType.Centripetal)
        {
            if (controlPoints == null)
                throw new ArgumentNullException(nameof(controlPoints));
            if (!ValidateInputs(controlPoints, closed, type, out string error))
                throw new ArgumentException(error, nameof(controlPoints));

            _pts = new Vector2d[controlPoints.Count];
            for (int i = 0; i < _pts.Length; ++i)
                _pts[i] = controlPoints[i];
            _closed = closed;
            _type = type;
            ControlPoints = new ReadOnlyCollection<Vector2d>(_pts);
        }

        CatmullRomCurve2(Vector2d[] copiedPoints, bool closed, CatmullRomType type)
        {
            _pts = copiedPoints;
            _closed = closed;
            _type = type;
            ControlPoints = new ReadOnlyCollection<Vector2d>(_pts);
        }

        /// <summary>
        /// Attempts to create a <see cref="CatmullRomCurve2"/> without throwing on invalid input.
        /// </summary>
        /// <param name="controlPoints">Control points (at least 2 for open, 3 for closed; finite and no consecutive coincident points).</param>
        /// <param name="closed">True for a closed loop, false for an open curve.</param>
        /// <param name="type">Knot parameterization mode.</param>
        /// <returns>The created curve, or null if inputs are invalid.</returns>
        public static CatmullRomCurve2? TryCreate(
            IReadOnlyList<Vector2d>? controlPoints,
            bool closed = false,
            CatmullRomType type = CatmullRomType.Centripetal)
        {
            TryCreate(controlPoints, closed, type, out CatmullRomCurve2? curve);
            return curve;
        }

        /// <summary>
        /// Attempts to create a <see cref="CatmullRomCurve2"/> without throwing on invalid input.
        /// </summary>
        /// <param name="controlPoints">Control points (at least 2 for open, 3 for closed; finite and no consecutive coincident points).</param>
        /// <param name="closed">True for a closed loop, false for an open curve.</param>
        /// <param name="type">Knot parameterization mode.</param>
        /// <param name="curve">Receives the created curve when this method returns true; otherwise null.</param>
        /// <returns>True if the curve was created; false if inputs are invalid.</returns>
        public static bool TryCreate(
            IReadOnlyList<Vector2d>? controlPoints,
            bool closed,
            CatmullRomType type,
            out CatmullRomCurve2? curve)
        {
            if (controlPoints == null || !ValidateInputs(controlPoints, closed, type, out _)) {
                curve = null;
                return false;
            }
            var copy = new Vector2d[controlPoints.Count];
            for (int i = 0; i < copy.Length; ++i)
                copy[i] = controlPoints[i];
            curve = new CatmullRomCurve2(copy, closed, type);
            return true;
        }

        /// <summary>
        /// Evaluates the curve position at global parameter <paramref name="t"/> (clamped to <c>[0, 1]</c>).
        /// </summary>
        public Vector2d Sample(double t)
        {
            MapParameter(t, out int seg, out double u);
            return EvaluatePosition(seg, u);
        }

        /// <summary>
        /// Evaluates the analytic first derivative <c>dP/dt</c> with respect to global parameter <paramref name="t"/> (clamped to <c>[0, 1]</c>).
        /// </summary>
        public Vector2d Derivative1(double t)
        {
            MapParameter(t, out int seg, out double u);
            EvaluateLocal(seg, u, out _, out Vector2d pu, out _);
            return (double)SegmentCount * pu;
        }

        /// <summary>
        /// Evaluates the analytic second derivative <c>d^2P/dt^2</c> with respect to global parameter <paramref name="t"/> (clamped to <c>[0, 1]</c>).
        /// </summary>
        public Vector2d Derivative2(double t)
        {
            MapParameter(t, out int seg, out double u);
            EvaluateLocal(seg, u, out _, out _, out Vector2d puu);
            double m = SegmentCount;
            return (m * m) * puu;
        }

        /// <summary>
        /// Evaluates the unit forward tangent vector at global parameter <paramref name="t"/> (clamped to <c>[0, 1]</c>).
        /// </summary>
        public Vector2d Tangent(double t)
        {
            MapParameter(t, out int seg, out double u);
            return EvaluateTangent(seg, u);
        }

        /// <summary>
        /// Evaluates the unit right-hand normal <c>(ty, -tx)</c> where <c>(tx, ty)</c> is <see cref="Tangent(double)"/>.
        /// Points outward for a counter-clockwise closed loop.
        /// </summary>
        public Vector2d Normal(double t)
        {
            Vector2d tan = Tangent(t);
            return new Vector2d(tan.y, -tan.x);
        }

        /// <summary>
        /// Evaluates the signed curvature <c>(x' y'' - y' x'') / (x'^2 + y'^2)^(3/2)</c> at global parameter <paramref name="t"/> (clamped to <c>[0, 1]</c>).
        /// </summary>
        public double Curvature(double t)
        {
            MapParameter(t, out int seg, out double u);
            EvaluateLocal(seg, u, out _, out Vector2d pu, out Vector2d puu);
            if (!pu.IsFinite || !puu.IsFinite)
                return double.NaN;
            double len = SafeLength(pu);
            if (!MathUtil.IsFinite(len))
                return double.NaN;
            if (len == 0.0)
                return 0.0;
            double tx = pu.x / len;
            double ty = pu.y / len;
            double ax = puu.x / len;
            double ay = puu.y / len;
            return (tx * ay - ty * ax) / len;
        }

        /// <summary>
        /// Samples the curve uniformly with <paramref name="samplesPerSegment"/> subdivisions per spline segment.
        /// Closed curves omit the duplicate closing vertex so the array can build a <see cref="Polygon2d"/> directly.
        /// </summary>
        /// <exception cref="ArgumentOutOfRangeException"><paramref name="samplesPerSegment"/> is less than 1 or total sample count exceeds <see cref="MaxUniformOutputSamples"/>.</exception>
        public Vector2d[] SampleUniform(int samplesPerSegment)
        {
            if (samplesPerSegment < 1)
                throw new ArgumentOutOfRangeException(nameof(samplesPerSegment), "samplesPerSegment must be at least 1.");

            int segCount = SegmentCount;
            long countLong = (long)segCount * samplesPerSegment + (_closed ? 0L : 1L);
            if (countLong > MaxUniformOutputSamples)
                throw new ArgumentOutOfRangeException(nameof(samplesPerSegment), $"Total sample count {countLong} exceeds limit {MaxUniformOutputSamples}.");

            int count = (int)countLong;
            var result = new Vector2d[count];
            int idx = 0;
            for (int seg = 0; seg < segCount; ++seg) {
                for (int k = 0; k < samplesPerSegment; ++k) {
                    double u = (double)k / samplesPerSegment;
                    result[idx++] = EvaluatePosition(seg, u);
                }
            }
            if (!_closed)
                result[idx] = _pts[_pts.Length - 1];
            return result;
        }

        /// <summary>
        /// Samples the curve adaptively using a recursive midpoint chord-error and tangent-angle flatness criterion.
        /// Deterministic left-to-right output order; scales identically under power-of-two coordinate scaling when
        /// <paramref name="maxChordError"/> scales by the same power of two.
        /// </summary>
        /// <param name="maxChordError">Maximum allowed chord deviation at a segment midpoint (must be finite and &gt; 0).</param>
        /// <param name="maxAngleDegrees">Maximum allowed tangent angle change across a span in degrees (default 10; must be finite and &gt; 0).</param>
        /// <param name="maxSubdivisionsPerSegment">Maximum binary subdivision depth per spline segment (default 8; must be in [0, 20]).</param>
        /// <param name="maxSamples">Maximum total output samples permitted (default <see cref="MaxDefaultAdaptiveSamples"/>; must be &gt;= 2).</param>
        /// <returns>Ordered sample points along the curve (closed curves omit the duplicate closing point).</returns>
        /// <exception cref="InvalidOperationException">Thrown when adaptive subdivision exceeds <paramref name="maxSamples"/>.</exception>
        public Vector2d[] SampleAdaptive(
            double maxChordError,
            double maxAngleDegrees = 10.0,
            int maxSubdivisionsPerSegment = 8,
            int maxSamples = MaxDefaultAdaptiveSamples)
        {
            if (!(maxChordError > 0.0) || !MathUtil.IsFinite(maxChordError))
                throw new ArgumentOutOfRangeException(nameof(maxChordError), "maxChordError must be finite and positive.");
            if (!(maxAngleDegrees > 0.0) || !MathUtil.IsFinite(maxAngleDegrees))
                throw new ArgumentOutOfRangeException(nameof(maxAngleDegrees), "maxAngleDegrees must be finite and positive.");
            if (maxSubdivisionsPerSegment < 0 || maxSubdivisionsPerSegment > 20)
                throw new ArgumentOutOfRangeException(nameof(maxSubdivisionsPerSegment), "maxSubdivisionsPerSegment must be in [0, 20].");
            if (maxSamples < 2)
                throw new ArgumentOutOfRangeException(nameof(maxSamples), "maxSamples must be at least 2.");

            double cosLimit = maxAngleDegrees >= 180.0
                ? -1.0
                : CoreMath.Cos(maxAngleDegrees * (Math.PI / 180.0));

            int segCount = SegmentCount;
            long initCapLong = (long)segCount * 4 + 1;
            int initCap = (int)Math.Min(initCapLong, maxSamples);
            var result = new List<Vector2d>(initCap) { _pts[0] };

            for (int seg = 0; seg < segCount; ++seg) {
                Vector2d p0 = _pts[seg];
                Vector2d p1 = _pts[(seg + 1) % _pts.Length];
                Vector2d t0 = EvaluateTangent(seg, 0.0);
                Vector2d t1 = EvaluateTangent(seg, 1.0);
                bool omitEnd = _closed && seg == segCount - 1;
                SubdivideAdaptive(
                    seg, 0.0, 1.0, p0, p1, t0, t1,
                    0, maxSubdivisionsPerSegment, maxChordError, cosLimit,
                    omitEnd, maxSamples, result);
            }

            return result.ToArray();
        }

        /// <summary>
        /// Converts the curve to a <see cref="PolyLine2d"/> using uniform sampling.
        /// </summary>
        public PolyLine2d ToPolyLine2d(int samplesPerSegment = 8)
        {
            return new PolyLine2d(SampleUniform(samplesPerSegment));
        }

        /// <summary>
        /// Converts the curve to a <see cref="PolyLine2d"/> using adaptive curvature-aware sampling.
        /// </summary>
        public PolyLine2d ToPolyLine2dAdaptive(
            double maxChordError,
            double maxAngleDegrees = 10.0,
            int maxSubdivisionsPerSegment = 8,
            int maxSamples = MaxDefaultAdaptiveSamples)
        {
            return new PolyLine2d(SampleAdaptive(maxChordError, maxAngleDegrees, maxSubdivisionsPerSegment, maxSamples));
        }

        /// <summary>
        /// Converts a closed curve to a <see cref="Polygon2d"/> using uniform sampling.
        /// </summary>
        /// <exception cref="InvalidOperationException">Thrown when <see cref="Closed"/> is false.</exception>
        public Polygon2d ToPolygon2d(int samplesPerSegment = 8)
        {
            if (!_closed)
                throw new InvalidOperationException("ToPolygon2d requires a closed CatmullRomCurve2.");
            return new Polygon2d(SampleUniform(samplesPerSegment));
        }

        /// <summary>
        /// Converts a closed curve to a <see cref="Polygon2d"/> using adaptive curvature-aware sampling.
        /// </summary>
        /// <exception cref="InvalidOperationException">Thrown when <see cref="Closed"/> is false.</exception>
        public Polygon2d ToPolygon2dAdaptive(
            double maxChordError,
            double maxAngleDegrees = 10.0,
            int maxSubdivisionsPerSegment = 8,
            int maxSamples = MaxDefaultAdaptiveSamples)
        {
            if (!_closed)
                throw new InvalidOperationException("ToPolygon2dAdaptive requires a closed CatmullRomCurve2.");
            return new Polygon2d(SampleAdaptive(maxChordError, maxAngleDegrees, maxSubdivisionsPerSegment, maxSamples));
        }

        void SubdivideAdaptive(
            int seg,
            double u0,
            double u1,
            Vector2d p0,
            Vector2d p1,
            Vector2d t0,
            Vector2d t1,
            int depth,
            int maxDepth,
            double maxChordError,
            double cosLimit,
            bool omitEnd,
            int maxSamples,
            List<Vector2d> output)
        {
            if (depth < maxDepth) {
                double um = 0.5 * (u0 + u1);
                Vector2d pm = EvaluatePosition(seg, um);
                Vector2d tm = EvaluateTangent(seg, um);

                double chordErr = DistancePointToSegment(pm, p0, p1);
                bool nonFiniteTan = !t0.IsFinite || !tm.IsFinite || !t1.IsFinite;
                bool needSplit = nonFiniteTan
                    || chordErr > maxChordError
                    || (t0.x * t1.x + t0.y * t1.y) < cosLimit
                    || (t0.x * tm.x + t0.y * tm.y) < cosLimit
                    || (tm.x * t1.x + tm.y * t1.y) < cosLimit;

                if (needSplit) {
                    SubdivideAdaptive(seg, u0, um, p0, pm, t0, tm, depth + 1, maxDepth, maxChordError, cosLimit, false, maxSamples, output);
                    SubdivideAdaptive(seg, um, u1, pm, p1, tm, t1, depth + 1, maxDepth, maxChordError, cosLimit, omitEnd, maxSamples, output);
                    return;
                }
            }

            if (!omitEnd) {
                if (output.Count >= maxSamples)
                    throw new InvalidOperationException($"SampleAdaptive exceeded maxSamples limit ({maxSamples}).");
                output.Add(p1);
            }
        }

        void MapParameter(double t, out int seg, out double u)
        {
            if (double.IsNaN(t))
                throw new ArgumentOutOfRangeException(nameof(t), "Parameter t must not be NaN.");

            int segCount = SegmentCount;
            if (t <= 0.0) {
                seg = 0;
                u = 0.0;
            } else if (t >= 1.0) {
                seg = segCount - 1;
                u = 1.0;
            } else {
                double scaled = t * segCount;
                seg = (int)scaled;
                if (seg >= segCount) {
                    seg = segCount - 1;
                    u = 1.0;
                } else {
                    u = scaled - seg;
                }
            }
        }

        // Computes local edge deltas d01 = Q1 - Q0, d12 = Q2 - Q1, d23 = Q3 - Q2 without forming overflowing phantom points.
        void GetSegmentDeltas(int seg, out Vector2d q1, out Vector2d q2, out Vector2d d01, out Vector2d d12, out Vector2d d23)
        {
            int n = _pts.Length;
            if (_closed) {
                Vector2d q0 = _pts[(seg - 1 + n) % n];
                q1 = _pts[seg];
                q2 = _pts[(seg + 1) % n];
                Vector2d q3 = _pts[(seg + 2) % n];
                d01 = q1 - q0;
                d12 = q2 - q1;
                d23 = q3 - q2;
            } else {
                q1 = _pts[seg];
                q2 = _pts[seg + 1];
                d12 = q2 - q1;
                d01 = seg == 0 ? d12 : (q1 - _pts[seg - 1]);
                d23 = seg + 2 < n ? (_pts[seg + 2] - q2) : d12;
            }
        }

        void ComputeEdgeBasis(Vector2d d01, Vector2d d12, Vector2d d23,
            out Vector2d v1, out Vector2d v2, out Vector2d v3,
            out double r10, out double r12)
        {
            double l0 = SafeLength(d01);
            double l1 = SafeLength(d12);
            double l2 = SafeLength(d23);

            v2 = d12;
            if (_type == CatmullRomType.Uniform) {
                v1 = d01;
                v3 = d23;
                r10 = 0.5;
                r12 = 0.5;
                return;
            }

            Vector2d t01 = new Vector2d(d01.x / l0, d01.y / l0);
            Vector2d t23 = new Vector2d(d23.x / l2, d23.y / l2);

            if (_type == CatmullRomType.Chordal) {
                v1 = l1 * t01;
                v3 = l1 * t23;
                r10 = l1 / (l0 + l1);
                r12 = l1 / (l1 + l2);
                return;
            }

            // Centripetal: h_i = sqrt(L_i). Pre-multiply sqrt(L1) * sqrt(L0) in balanced exponent range to avoid overflow at 1e308.
            double s0 = Math.Sqrt(l0);
            double s1 = Math.Sqrt(l1);
            double s2 = Math.Sqrt(l2);
            double s10 = ScaledSqrtProduct(s1, s0);
            double s12 = ScaledSqrtProduct(s1, s2);
            v1 = s10 * t01;
            v3 = s12 * t23;
            r10 = s1 / (s0 + s1);
            r12 = s1 / (s1 + s2);
        }

        static double ScaledSqrtProduct(double a, double b)
        {
            double prod = a * b;
            if (MathUtil.IsFinite(prod))
                return prod;
            // Both a and b are near 1e154: rescale one down by 2^-512, multiply, then shift back.
            return ExactPoint3.ScaleB(a * ExactPoint3.ScaleB(b, -512), 512);
        }

        Vector2d EvaluatePosition(int seg, double u)
        {
            GetSegmentDeltas(seg, out Vector2d q1, out Vector2d q2, out Vector2d d01, out Vector2d d12, out Vector2d d23);
            if (u == 0.0)
                return q1;
            if (u == 1.0)
                return q2;

            ComputeEdgeBasis(d01, d12, d23, out Vector2d v1, out Vector2d v2, out Vector2d v3, out double r10, out double r12);

            double oneMinusU = 1.0 - u;
            Vector2d a1 = u * v1;
            Vector2d a2 = u * v2;
            Vector2d a3 = v2 + (u - 1.0) * v3;

            double w1a = oneMinusU * r10;
            double w1b = 1.0 - w1a;
            Vector2d b1 = w1a * a1 + w1b * a2;

            double w2b = u * r12;
            double w2a = 1.0 - w2b;
            Vector2d b2 = w2a * a2 + w2b * a3;

            return q1 + (oneMinusU * b1 + u * b2);
        }

        // Computes position, dP/du (pu), and d^2P/du^2 (puu) directly in local parameter u in [0, 1] without h*h or 1/h.
        void EvaluateLocal(
            int seg,
            double u,
            out Vector2d pos,
            out Vector2d pu,
            out Vector2d puu)
        {
            GetSegmentDeltas(seg, out Vector2d q1, out _, out Vector2d d01, out Vector2d d12, out Vector2d d23);
            ComputeEdgeBasis(d01, d12, d23, out Vector2d v1, out Vector2d v2, out Vector2d v3, out double r10, out double r12);

            double oneMinusU = 1.0 - u;
            Vector2d a1 = u * v1;
            Vector2d a2 = u * v2;
            Vector2d a3 = v2 + (u - 1.0) * v3;

            double w1a = oneMinusU * r10;
            double w1b = 1.0 - w1a;
            Vector2d b1 = w1a * a1 + w1b * a2;

            double w2b = u * r12;
            double w2a = 1.0 - w2b;
            Vector2d b2 = w2a * a2 + w2b * a3;

            pos = q1 + (oneMinusU * b1 + u * b2);

            Vector2d b1u = w1a * v1 + w1b * v2 + r10 * (a2 - a1);
            Vector2d b2u = w2a * v2 + w2b * v3 + r12 * (a3 - a2);
            pu = oneMinusU * b1u + u * b2u + (b2 - b1);

            Vector2d b1uu = (2.0 * r10) * (v2 - v1);
            Vector2d b2uu = (2.0 * r12) * (v3 - v2);
            puu = oneMinusU * b1uu + u * b2uu + 2.0 * (b2u - b1u);
        }

        Vector2d EvaluateTangent(int seg, double u)
        {
            EvaluateLocal(seg, u, out _, out Vector2d pu, out _);
            if (!pu.IsFinite)
                return new Vector2d(double.NaN, double.NaN);
            double len = SafeLength(pu);
            if (!MathUtil.IsFinite(len))
                return new Vector2d(double.NaN, double.NaN);
            if (len > 0.0)
                return new Vector2d(pu.x / len, pu.y / len);

            GetSegmentDeltas(seg, out _, out _, out _, out Vector2d d12, out _);
            double chordLen = SafeLength(d12);
            return chordLen > 0.0 && MathUtil.IsFinite(chordLen)
                ? new Vector2d(d12.x / chordLen, d12.y / chordLen)
                : Vector2d.AxisX;
        }

        static bool ValidateInputs(
            IReadOnlyList<Vector2d> pts,
            bool closed,
            CatmullRomType type,
            out string error)
        {
            if (!Enum.IsDefined(typeof(CatmullRomType), type)) {
                error = $"Invalid CatmullRomType value: {type}.";
                return false;
            }
            int minCount = closed ? 3 : 2;
            if (pts.Count < minCount) {
                error = closed
                    ? "A closed CatmullRomCurve2 requires at least 3 control points."
                    : "An open CatmullRomCurve2 requires at least 2 control points.";
                return false;
            }
            for (int i = 0; i < pts.Count; ++i) {
                if (!pts[i].IsFinite) {
                    error = $"Control point {i} is not finite.";
                    return false;
                }
            }
            int edgeCount = closed ? pts.Count : pts.Count - 1;
            for (int i = 0; i < edgeCount; ++i) {
                Vector2d d = pts[(i + 1) % pts.Count] - pts[i];
                double len = SafeLength(d);
                if (!(len > 0.0) || !MathUtil.IsFinite(len)) {
                    error = $"Consecutive control points at index {i} are coincident or overflow double range.";
                    return false;
                }
            }
            error = string.Empty;
            return true;
        }

        internal static double SafeLength(Vector2d v)
        {
            double ax = Math.Abs(v.x);
            double ay = Math.Abs(v.y);
            double m = Math.Max(ax, ay);
            if (m == 0.0)
                return 0.0;
            if (!MathUtil.IsFinite(m))
                return double.PositiveInfinity;
            double rx = ax / m;
            double ry = ay / m;
            return m * Math.Sqrt(rx * rx + ry * ry);
        }

        static double DistancePointToSegment(Vector2d p, Vector2d a, Vector2d b)
        {
            Vector2d ab = b - a;
            double abLen = SafeLength(ab);
            if (abLen == 0.0)
                return SafeLength(p - a);
            if (!MathUtil.IsFinite(abLen))
                return double.PositiveInfinity;
            Vector2d dir = new Vector2d(ab.x / abLen, ab.y / abLen);
            Vector2d ap = p - a;
            double proj = ap.x * dir.x + ap.y * dir.y;
            if (proj <= 0.0)
                return SafeLength(ap);
            if (proj >= abLen)
                return SafeLength(p - b);
            return SafeLength(ap - proj * dir);
        }
    }
}
