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
    /// </summary>
    public sealed class CatmullRomCurve2
    {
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
        /// Evaluates the curve position at global parameter <paramref name="t"/> in <c>[0, 1]</c>.
        /// </summary>
        public Vector2d Sample(double t)
        {
            MapParameter(t, out int seg, out double u);
            return EvaluatePosition(seg, u);
        }

        /// <summary>
        /// Evaluates the analytic first derivative <c>dP/dt</c> with respect to global parameter <paramref name="t"/> in <c>[0, 1]</c>.
        /// </summary>
        public Vector2d Derivative1(double t)
        {
            MapParameter(t, out int seg, out double u);
            EvaluateLocal(seg, u, out _, out Vector2d dC, out _, out double h1);
            return (SegmentCount * h1) * dC;
        }

        /// <summary>
        /// Evaluates the analytic second derivative <c>d^2P/dt^2</c> with respect to global parameter <paramref name="t"/> in <c>[0, 1]</c>.
        /// </summary>
        public Vector2d Derivative2(double t)
        {
            MapParameter(t, out int seg, out double u);
            EvaluateLocal(seg, u, out _, out _, out Vector2d ddC, out double h1);
            double alpha = SegmentCount * h1;
            return (alpha * alpha) * ddC;
        }

        /// <summary>
        /// Evaluates the unit forward tangent vector at global parameter <paramref name="t"/> in <c>[0, 1]</c>.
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
        /// Evaluates the signed curvature <c>(x' y'' - y' x'') / (x'^2 + y'^2)^(3/2)</c> at global parameter <paramref name="t"/> in <c>[0, 1]</c>.
        /// </summary>
        public double Curvature(double t)
        {
            MapParameter(t, out int seg, out double u);
            EvaluateLocal(seg, u, out _, out Vector2d dC, out Vector2d ddC, out _);
            double len = SafeLength(dC);
            if (len == 0.0)
                return 0.0;
            double tx = dC.x / len;
            double ty = dC.y / len;
            double ax = ddC.x / len;
            double ay = ddC.y / len;
            return (tx * ay - ty * ax) / len;
        }

        /// <summary>
        /// Samples the curve uniformly with <paramref name="samplesPerSegment"/> subdivisions per spline segment.
        /// Closed curves omit the duplicate closing vertex so the array can build a <see cref="Polygon2d"/> directly.
        /// </summary>
        public Vector2d[] SampleUniform(int samplesPerSegment)
        {
            if (samplesPerSegment < 1)
                throw new ArgumentOutOfRangeException(nameof(samplesPerSegment), "samplesPerSegment must be at least 1.");

            int segCount = SegmentCount;
            int count = _closed ? segCount * samplesPerSegment : segCount * samplesPerSegment + 1;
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
        /// <returns>Ordered sample points along the curve (closed curves omit the duplicate closing point).</returns>
        public Vector2d[] SampleAdaptive(
            double maxChordError,
            double maxAngleDegrees = 10.0,
            int maxSubdivisionsPerSegment = 8)
        {
            if (!(maxChordError > 0.0) || double.IsInfinity(maxChordError))
                throw new ArgumentOutOfRangeException(nameof(maxChordError), "maxChordError must be finite and positive.");
            if (!(maxAngleDegrees > 0.0) || double.IsInfinity(maxAngleDegrees))
                throw new ArgumentOutOfRangeException(nameof(maxAngleDegrees), "maxAngleDegrees must be finite and positive.");
            if (maxSubdivisionsPerSegment < 0 || maxSubdivisionsPerSegment > 20)
                throw new ArgumentOutOfRangeException(nameof(maxSubdivisionsPerSegment), "maxSubdivisionsPerSegment must be in [0, 20].");

            double cosLimit = maxAngleDegrees >= 180.0
                ? -1.0
                : CoreMath.Cos(maxAngleDegrees * (Math.PI / 180.0));

            int segCount = SegmentCount;
            var result = new List<Vector2d>(segCount * 4 + 1) { _pts[0] };

            for (int seg = 0; seg < segCount; ++seg) {
                Vector2d p0 = _pts[seg];
                Vector2d p1 = _pts[(seg + 1) % _pts.Length];
                Vector2d t0 = EvaluateTangent(seg, 0.0);
                Vector2d t1 = EvaluateTangent(seg, 1.0);
                bool omitEnd = _closed && seg == segCount - 1;
                SubdivideAdaptive(
                    seg, 0.0, 1.0, p0, p1, t0, t1,
                    0, maxSubdivisionsPerSegment, maxChordError, cosLimit,
                    omitEnd, result);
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
            int maxSubdivisionsPerSegment = 8)
        {
            return new PolyLine2d(SampleAdaptive(maxChordError, maxAngleDegrees, maxSubdivisionsPerSegment));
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
            int maxSubdivisionsPerSegment = 8)
        {
            if (!_closed)
                throw new InvalidOperationException("ToPolygon2dAdaptive requires a closed CatmullRomCurve2.");
            return new Polygon2d(SampleAdaptive(maxChordError, maxAngleDegrees, maxSubdivisionsPerSegment));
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
            List<Vector2d> output)
        {
            if (depth < maxDepth) {
                double um = 0.5 * (u0 + u1);
                Vector2d pm = EvaluatePosition(seg, um);
                Vector2d tm = EvaluateTangent(seg, um);

                double chordErr = DistancePointToSegment(pm, p0, p1);
                bool needSplit = chordErr > maxChordError
                    || (t0.x * t1.x + t0.y * t1.y) < cosLimit
                    || (t0.x * tm.x + t0.y * tm.y) < cosLimit
                    || (tm.x * t1.x + tm.y * t1.y) < cosLimit;

                if (needSplit) {
                    SubdivideAdaptive(seg, u0, um, p0, pm, t0, tm, depth + 1, maxDepth, maxChordError, cosLimit, false, output);
                    SubdivideAdaptive(seg, um, u1, pm, p1, tm, t1, depth + 1, maxDepth, maxChordError, cosLimit, omitEnd, output);
                    return;
                }
            }

            if (!omitEnd)
                output.Add(p1);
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

        void GetSegmentPoints(int seg, out Vector2d q0, out Vector2d q1, out Vector2d q2, out Vector2d q3)
        {
            int n = _pts.Length;
            if (_closed) {
                q0 = _pts[(seg - 1 + n) % n];
                q1 = _pts[seg];
                q2 = _pts[(seg + 1) % n];
                q3 = _pts[(seg + 2) % n];
            } else {
                q1 = _pts[seg];
                q2 = _pts[seg + 1];
                q0 = seg == 0 ? q1 + (q1 - q2) : _pts[seg - 1];
                q3 = seg + 2 < n ? _pts[seg + 2] : q2 + (q2 - q1);
            }
        }

        double KnotInterval(Vector2d d)
        {
            switch (_type) {
                case CatmullRomType.Uniform:
                    return 1.0;
                case CatmullRomType.Chordal:
                    return SafeLength(d);
                case CatmullRomType.Centripetal:
                    return Math.Sqrt(SafeLength(d));
                default:
                    throw new InvalidOperationException($"Unsupported CatmullRomType: {_type}");
            }
        }

        Vector2d EvaluatePosition(int seg, double u)
        {
            GetSegmentPoints(seg, out Vector2d q0, out Vector2d q1, out Vector2d q2, out Vector2d q3);
            if (u == 0.0)
                return q1;
            if (u == 1.0)
                return q2;

            Vector2d p0 = q0 - q1;
            Vector2d p2 = q2 - q1;
            Vector2d p3 = q3 - q1;

            double h0 = KnotInterval(p0);
            double h1 = KnotInterval(p2);
            double h2 = KnotInterval(q3 - q2);

            double d20 = h0 + h1;
            double d31 = h1 + h2;
            double tau = u * h1;

            Vector2d a1 = (-tau / h0) * p0;
            Vector2d a2 = u * p2;
            Vector2d a3 = p2 + (((u - 1.0) * h1) / h2) * (p3 - p2);

            double w1a = ((1.0 - u) * h1) / d20;
            double w1b = 1.0 - w1a;
            Vector2d b1 = w1a * a1 + w1b * a2;

            double w2b = tau / d31;
            double w2a = 1.0 - w2b;
            Vector2d b2 = w2a * a2 + w2b * a3;

            return q1 + ((1.0 - u) * b1 + u * b2);
        }

        void EvaluateLocal(
            int seg,
            double u,
            out Vector2d pos,
            out Vector2d dC,
            out Vector2d ddC,
            out double h1)
        {
            GetSegmentPoints(seg, out Vector2d q0, out Vector2d q1, out Vector2d q2, out Vector2d q3);

            Vector2d p0 = q0 - q1;
            Vector2d p2 = q2 - q1;
            Vector2d p3 = q3 - q1;

            double h0 = KnotInterval(p0);
            h1 = KnotInterval(p2);
            double h2 = KnotInterval(q3 - q2);

            double d20 = h0 + h1;
            double d31 = h1 + h2;
            double tau = u * h1;

            Vector2d a1 = (-tau / h0) * p0;
            Vector2d a2 = u * p2;
            Vector2d a3 = p2 + (((u - 1.0) * h1) / h2) * (p3 - p2);

            double w1a = ((1.0 - u) * h1) / d20;
            double w1b = 1.0 - w1a;
            Vector2d b1 = w1a * a1 + w1b * a2;

            double w2b = tau / d31;
            double w2a = 1.0 - w2b;
            Vector2d b2 = w2a * a2 + w2b * a3;

            Vector2d c = (1.0 - u) * b1 + u * b2;
            pos = q1 + c;

            Vector2d da1 = (-1.0 / h0) * p0;
            Vector2d da2 = (1.0 / h1) * p2;
            Vector2d da3 = (1.0 / h2) * (p3 - p2);

            Vector2d db1 = w1a * da1 + w1b * da2 + (1.0 / d20) * (a2 - a1);
            Vector2d db2 = w2a * da2 + w2b * da3 + (1.0 / d31) * (a3 - a2);

            dC = (1.0 - u) * db1 + u * db2 + (1.0 / h1) * (b2 - b1);

            Vector2d ddb1 = (2.0 / d20) * (da2 - da1);
            Vector2d ddb2 = (2.0 / d31) * (da3 - da2);
            ddC = (1.0 - u) * ddb1 + u * ddb2 + (2.0 / h1) * (db2 - db1);
        }

        Vector2d EvaluateTangent(int seg, double u)
        {
            EvaluateLocal(seg, u, out _, out Vector2d dC, out _, out _);
            double len = SafeLength(dC);
            if (len > 0.0)
                return new Vector2d(dC.x / len, dC.y / len);

            GetSegmentPoints(seg, out _, out Vector2d q1, out Vector2d q2, out _);
            Vector2d chord = q2 - q1;
            double chordLen = SafeLength(chord);
            return chordLen > 0.0 ? new Vector2d(chord.x / chordLen, chord.y / chordLen) : Vector2d.AxisX;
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
                if (!(len > 0.0) || double.IsInfinity(len)) {
                    error = $"Consecutive control points at index {i} are coincident or overflow double range.";
                    return false;
                }
            }
            error = string.Empty;
            return true;
        }

        static double SafeLength(Vector2d v)
        {
            double ax = Math.Abs(v.x);
            double ay = Math.Abs(v.y);
            double m = Math.Max(ax, ay);
            if (m == 0.0)
                return 0.0;
            if (double.IsInfinity(m))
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
