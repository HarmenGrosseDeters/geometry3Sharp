// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#nullable enable

using System;
using System.Collections.Generic;
using g3.CoreMathPort;

namespace g3
{
    /// <summary>
    /// Outcome status of <see cref="PolygonFillet2d"/>.
    /// </summary>
    public enum PolygonFilletStatus
    {
        /// <summary> <see cref="PolygonFillet2d.Compute"/> has not yet been called. </summary>
        NotComputed = 0,
        /// <summary> All corners were filleted at the requested <see cref="PolygonFillet2d.Radius"/>. </summary>
        Success = 1,
        /// <summary> Succeeded, with one or more corners clamped to prevent adjacent arcs along any shared edge from overlapping. </summary>
        SuccessClamped = 2,
        /// <summary> Input polygon or parameters are invalid or overflowed finite double range. </summary>
        InvalidInput = 3
    }

    /// <summary>
    /// 2D polygon corner rounding for a single <see cref="Polygon2d"/> or a <see cref="GeneralPolygon2d"/>
    /// (outer ring and holes), with proportional per-edge trim clamping so adjacent fillet arcs along each
    /// shared edge never overlap.
    /// <para>
    /// Preserves original ring winding (counter-clockwise outer, clockwise holes). Assumes simple, non-zero-area
    /// rings; per-edge clamping prevents overlap between adjacent corners on every edge, though non-adjacent
    /// thin waists narrower than <c>2 * Radius</c> are not offset-clipped.
    /// </para>
    /// </summary>
    public sealed class PolygonFillet2d
    {
        /// <summary> Upper bound on <see cref="ArcSegments"/> to prevent integer overflow and unbounded allocation. </summary>
        public const int MaxArcSegments = 1024;

        const int MaxTotalOutputVertices = 10_000_000;

        /// <summary> Single polygon to fillet (mutually exclusive with <see cref="InputGeneralPolygon"/>). </summary>
        public Polygon2d? InputPolygon;

        /// <summary> General polygon with outer ring and holes to fillet (mutually exclusive with <see cref="InputPolygon"/>). </summary>
        public GeneralPolygon2d? InputGeneralPolygon;

        /// <summary> Target fillet radius (must be finite and &gt;= 0). </summary>
        public double Radius;

        /// <summary> Number of circular arc segments per rounded corner (must be in [1, <see cref="MaxArcSegments"/>]). </summary>
        public int ArcSegments = 6;

        /// <summary> Corners with turning angle strictly below this threshold in degrees are left unrounded. </summary>
        public double MinTurnAngleDegrees = 1.0;

        /// <summary> If true (default), proportionally clamps adjacent tangent trim lengths per edge to at most 98% of the edge length. </summary>
        public bool ClampRadiusPerEdge = true;

        /// <summary> Outcome status of the most recent <see cref="Compute"/> call. </summary>
        public PolygonFilletStatus Status { get; private set; } = PolygonFilletStatus.NotComputed;

        /// <summary> Diagnostic message when <see cref="Status"/> is <see cref="PolygonFilletStatus.InvalidInput"/>. </summary>
        public string Error { get; private set; } = string.Empty;

        /// <summary> Filleted polygon when <see cref="InputPolygon"/> was provided and <see cref="Compute"/> succeeded. </summary>
        public Polygon2d? ResultPolygon { get; private set; }

        /// <summary> Filleted general polygon when <see cref="InputGeneralPolygon"/> was provided and <see cref="Compute"/> succeeded. </summary>
        public GeneralPolygon2d? ResultGeneralPolygon { get; private set; }

        /// <summary> Number of corners whose fillet trim length was reduced by per-edge clamping. </summary>
        public int ClampedCornerCount { get; private set; }

        /// <summary>
        /// Computes the filleted polygon(s). Reusable across multiple calls on the same instance.
        /// </summary>
        /// <returns>True on <see cref="PolygonFilletStatus.Success"/> or <see cref="PolygonFilletStatus.SuccessClamped"/>; false otherwise.</returns>
        public bool Compute()
        {
            Status = PolygonFilletStatus.NotComputed;
            Error = string.Empty;
            ResultPolygon = null;
            ResultGeneralPolygon = null;
            ClampedCornerCount = 0;

            if ((InputPolygon == null && InputGeneralPolygon == null) ||
                (InputPolygon != null && InputGeneralPolygon != null)) {
                return Fail("Set either InputPolygon or InputGeneralPolygon (exclusively).");
            }
            if (!(Radius >= 0.0) || !MathUtil.IsFinite(Radius))
                return Fail("Radius must be finite and non-negative.");
            if (ArcSegments < 1 || ArcSegments > MaxArcSegments)
                return Fail($"ArcSegments must be in [1, {MaxArcSegments}].");
            if (!(MinTurnAngleDegrees >= 0.0 && MinTurnAngleDegrees < 180.0))
                return Fail("MinTurnAngleDegrees must be finite and in [0, 180).");

            int clampedCount = 0;
            if (InputPolygon != null) {
                if (!FilletRing(InputPolygon, out Polygon2d? filleted, ref clampedCount, out string err))
                    return Fail(err);
                ResultPolygon = filleted;
            } else {
                GeneralPolygon2d gp = InputGeneralPolygon!;
                if (gp.Outer == null)
                    return Fail("InputGeneralPolygon.Outer must not be null.");
                if (!FilletRing(gp.Outer, out Polygon2d? filletedOuter, ref clampedCount, out string outerErr))
                    return Fail("Outer ring: " + outerErr);

                var resGp = new GeneralPolygon2d(filletedOuter!);
                for (int h = 0; h < gp.Holes.Count; ++h) {
                    Polygon2d hole = gp.Holes[h];
                    if (hole == null)
                        return Fail($"Hole {h} is null.");
                    if (!FilletRing(hole, out Polygon2d? filletedHole, ref clampedCount, out string holeErr))
                        return Fail($"Hole {h}: " + holeErr);
                    resGp.AddHole(filletedHole!, bCheckContainment: false, bCheckOrientation: false);
                }
                ResultGeneralPolygon = resGp;
            }

            ClampedCornerCount = clampedCount;
            Status = clampedCount > 0 ? PolygonFilletStatus.SuccessClamped : PolygonFilletStatus.Success;
            return true;
        }

        bool Fail(string message)
        {
            Status = PolygonFilletStatus.InvalidInput;
            Error = message;
            ResultPolygon = null;
            ResultGeneralPolygon = null;
            ClampedCornerCount = 0;
            return false;
        }

        bool FilletRing(Polygon2d ring, out Polygon2d? filleted, ref int clampedCount, out string error)
        {
            filleted = null;
            int rawN = ring.VertexCount;
            if (rawN < 3) {
                error = "Ring must have at least 3 vertices.";
                return false;
            }

            var cleaned = new List<Vector2d>(rawN);
            for (int i = 0; i < rawN; ++i) {
                Vector2d v = ring[i];
                if (!v.IsFinite) {
                    error = $"Vertex {i} is not finite.";
                    return false;
                }
                if (cleaned.Count == 0 || !SamePoint(cleaned[cleaned.Count - 1], v))
                    cleaned.Add(v);
            }
            while (cleaned.Count > 1 && SamePoint(cleaned[cleaned.Count - 1], cleaned[0]))
                cleaned.RemoveAt(cleaned.Count - 1);

            int n = cleaned.Count;
            if (n < 3) {
                error = "Ring must have at least 3 distinct consecutive vertices.";
                return false;
            }

            if (!HasNonZeroScaledArea(cleaned)) {
                error = "Ring has zero or non-finite signed area.";
                return false;
            }

            var edgeLen = new double[n];
            var edgeDir = new Vector2d[n];
            for (int i = 0; i < n; ++i) {
                Vector2d diff = cleaned[(i + 1) % n] - cleaned[i];
                double len = CatmullRomCurve2.SafeLength(diff);
                if (!(len > 0.0) || !MathUtil.IsFinite(len)) {
                    error = $"Edge {i} has zero length or overflows double range.";
                    return false;
                }
                edgeLen[i] = len;
                edgeDir[i] = new Vector2d(diff.x / len, diff.y / len);
            }

            if (Radius == 0.0) {
                filleted = new Polygon2d(cleaned);
                error = string.Empty;
                return true;
            }

            long maxOutVerts = (long)n * ((long)ArcSegments + 1L);
            if (maxOutVerts > MaxTotalOutputVertices) {
                error = $"Filleted vertex budget {maxOutVerts} exceeds limit {MaxTotalOutputVertices}.";
                return false;
            }

            double minAngleRad = MinTurnAngleDegrees * (Math.PI / 180.0);
            double sinMin = CoreMath.Sin(minAngleRad);
            double cosMin = CoreMath.Cos(minAngleRad);

            var active = new bool[n];
            var preClamped = new bool[n];
            var cosTurn = new double[n];
            var crossTurn = new double[n];
            var absSinTurn = new double[n];
            var tanHalfTurn = new double[n];
            var dWant = new double[n];

            for (int i = 0; i < n; ++i) {
                Vector2d u1 = edgeDir[(i - 1 + n) % n];
                Vector2d u2 = edgeDir[i];

                double c = u1.x * u2.x + u1.y * u2.y;
                if (c > 1.0) c = 1.0;
                else if (c < -1.0) c = -1.0;

                double s = u1.x * u2.y - u1.y * u2.x;
                double absS = Math.Abs(s);

                // Cancel-free tan(theta / 2) = |u2 - u1| / |u1 + u2|
                double lenSum = CatmullRomCurve2.SafeLength(u1 + u2);
                if (!(lenSum > 1e-12) || 1.0 + c <= 1e-12)
                    continue;

                bool belowMin = MinTurnAngleDegrees == 0.0
                    ? (absS == 0.0 && c > 0.0)
                    : (MinTurnAngleDegrees < 90.0 ? (c > 0.0 && absS < sinMin) : (c > cosMin));
                if (belowMin || absS == 0.0)
                    continue;

                double lenDiff = CatmullRomCurve2.SafeLength(u2 - u1);
                double tanHalf = lenDiff / lenSum;
                if (!(tanHalf > 0.0) || !MathUtil.IsFinite(tanHalf))
                    continue;

                double minEdge = Math.Min(edgeLen[(i - 1 + n) % n], edgeLen[i]);
                double capSingle = 0.98 * minEdge;
                double d;
                if (ClampRadiusPerEdge) {
                    if (tanHalf <= 1.0) {
                        double prod = Radius * tanHalf;
                        if (!MathUtil.IsFinite(prod) || prod > capSingle) {
                            d = capSingle;
                            preClamped[i] = true;
                        } else {
                            d = prod;
                        }
                    } else {
                        double maxRadius = capSingle / tanHalf;
                        if (Radius > maxRadius) {
                            d = capSingle;
                            preClamped[i] = true;
                        } else {
                            d = Radius * tanHalf;
                        }
                    }
                } else {
                    d = Radius * tanHalf;
                    if (!MathUtil.IsFinite(d)) {
                        error = $"Corner {i} tangent trim length overflows finite double range.";
                        return false;
                    }
                }

                active[i] = true;
                cosTurn[i] = c;
                crossTurn[i] = s;
                absSinTurn[i] = absS;
                tanHalfTurn[i] = tanHalf;
                dWant[i] = d;
            }

            var cornerScale = new double[n];
            for (int i = 0; i < n; ++i)
                cornerScale[i] = 1.0;

            if (ClampRadiusPerEdge) {
                for (int e = 0; e < n; ++e) {
                    int j = (e + 1) % n;
                    // Normalize by edge length so sum cannot overflow even at 1e308.
                    double r0 = dWant[e] / edgeLen[e];
                    double r1 = dWant[j] / edgeLen[e];
                    double rSum = r0 + r1;
                    if (rSum > 0.98) {
                        double sc = 0.98 / rSum;
                        if (sc < cornerScale[e]) cornerScale[e] = sc;
                        if (sc < cornerScale[j]) cornerScale[j] = sc;
                    }
                }
            }

            var outVerts = new List<Vector2d>((int)maxOutVerts);
            for (int i = 0; i < n; ++i) {
                if (!active[i]) {
                    outVerts.Add(cleaned[i]);
                    continue;
                }

                double scale = cornerScale[i];
                if (preClamped[i] || scale < 1.0)
                    clampedCount++;

                double d = dWant[i] * scale;
                if (!(d > 0.0)) {
                    outVerts.Add(cleaned[i]);
                    continue;
                }

                double c = cosTurn[i];
                double s = crossTurn[i];
                double absS = absSinTurn[i];
                double r = d / tanHalfTurn[i];
                if (!MathUtil.IsFinite(r)) {
                    error = $"Corner {i} arc radius overflows finite double range.";
                    return false;
                }

                Vector2d u1 = edgeDir[(i - 1 + n) % n];
                Vector2d u2 = edgeDir[i];
                double sigma = s > 0.0 ? 1.0 : -1.0;

                // Basis centered at arc circle center O_i:
                // ex points from O_i toward start tangent T1; ey = u1 points along incoming edge.
                Vector2d ex = new Vector2d(sigma * u1.y, -sigma * u1.x);
                Vector2d ey = u1;
                Vector2d oRel = (-d) * u1 - r * ex;
                double theta = CoreMath.Atan2(absS, c);

                Vector2d pCorner = cleaned[i];
                Vector2d t1Pt = pCorner - d * u1;
                Vector2d t2Pt = pCorner + d * u2;
                if (!t1Pt.IsFinite || !t2Pt.IsFinite || !oRel.IsFinite) {
                    error = $"Corner {i} fillet geometry overflows finite double range.";
                    return false;
                }

                outVerts.Add(t1Pt);
                for (int k = 1; k < ArcSegments; ++k) {
                    double phi = theta * ((double)k / ArcSegments);
                    double cp = CoreMath.Cos(phi);
                    double sp = CoreMath.Sin(phi);
                    Vector2d offset = oRel + r * (cp * ex + sp * ey);
                    Vector2d arcPt = pCorner + offset;
                    if (!arcPt.IsFinite) {
                        error = $"Corner {i} arc vertex overflows finite double range.";
                        return false;
                    }
                    outVerts.Add(arcPt);
                }
                outVerts.Add(t2Pt);
            }

            filleted = new Polygon2d(outVerts);
            error = string.Empty;
            return true;
        }

        internal static bool HasNonZeroScaledArea(List<Vector2d> pts)
        {
            double maxCoord = 0.0;
            for (int i = 0; i < pts.Count; ++i)
                maxCoord = Math.Max(maxCoord, Math.Max(Math.Abs(pts[i].x), Math.Abs(pts[i].y)));
            if (!(maxCoord > 0.0) || !MathUtil.IsFinite(maxCoord))
                return false;

            int exp = (int)(((BitConverter.DoubleToInt64Bits(maxCoord) >> 52) & 0x7FFL) - 1023L);
            int shift = -exp;
            double ox = ExactPoint3.ScaleB(pts[0].x, shift);
            double oy = ExactPoint3.ScaleB(pts[0].y, shift);

            double area2 = 0.0;
            for (int i = 1; i + 1 < pts.Count; ++i) {
                double x1 = ExactPoint3.ScaleB(pts[i].x, shift) - ox;
                double y1 = ExactPoint3.ScaleB(pts[i].y, shift) - oy;
                double x2 = ExactPoint3.ScaleB(pts[i + 1].x, shift) - ox;
                double y2 = ExactPoint3.ScaleB(pts[i + 1].y, shift) - oy;
                area2 += x1 * y2 - y1 * x2;
            }
            return MathUtil.IsFinite(area2) && area2 != 0.0;
        }

        static bool SamePoint(Vector2d a, Vector2d b) => a.x == b.x && a.y == b.y;
    }
}
