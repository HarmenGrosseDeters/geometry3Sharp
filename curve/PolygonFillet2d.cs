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
        /// <summary> Succeeded, with one or more corners clamped to prevent adjacent arcs from overlapping. </summary>
        SuccessClamped = 2,
        /// <summary> Input polygon or parameters are invalid. </summary>
        InvalidInput = 3
    }

    /// <summary>
    /// Intersection-free 2D polygon corner rounding for a single <see cref="Polygon2d"/> or a
    /// <see cref="GeneralPolygon2d"/> (outer ring and holes), with proportional per-edge trim clamping
    /// so adjacent fillet arcs never overlap.
    /// </summary>
    public sealed class PolygonFillet2d
    {
        /// <summary> Single polygon to fillet (mutually exclusive with <see cref="InputGeneralPolygon"/>). </summary>
        public Polygon2d? InputPolygon;

        /// <summary> General polygon with outer ring and holes to fillet (mutually exclusive with <see cref="InputPolygon"/>). </summary>
        public GeneralPolygon2d? InputGeneralPolygon;

        /// <summary> Target fillet radius (must be finite and &gt;= 0). </summary>
        public double Radius;

        /// <summary> Number of circular arc segments per rounded corner (must be &gt;= 1). </summary>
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
            if (!(Radius >= 0.0) || double.IsInfinity(Radius))
                return Fail("Radius must be finite and non-negative.");
            if (ArcSegments < 1)
                return Fail("ArcSegments must be at least 1.");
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

            if (Radius == 0.0) {
                filleted = new Polygon2d(cleaned);
                error = string.Empty;
                return true;
            }

            var edgeLen = new double[n];
            var edgeDir = new Vector2d[n];
            for (int i = 0; i < n; ++i) {
                Vector2d diff = cleaned[(i + 1) % n] - cleaned[i];
                double len = SafeLength(diff);
                if (!(len > 0.0) || double.IsInfinity(len)) {
                    error = $"Edge {i} has zero length or overflows double range.";
                    return false;
                }
                edgeLen[i] = len;
                edgeDir[i] = new Vector2d(diff.x / len, diff.y / len);
            }

            double minAngleRad = MinTurnAngleDegrees * (Math.PI / 180.0);
            double sinMin = CoreMath.Sin(minAngleRad);
            double cosMin = CoreMath.Cos(minAngleRad);

            var active = new bool[n];
            var cosTurn = new double[n];
            var crossTurn = new double[n];
            var absSinTurn = new double[n];
            var dWant = new double[n];

            for (int i = 0; i < n; ++i) {
                Vector2d u1 = edgeDir[(i - 1 + n) % n];
                Vector2d u2 = edgeDir[i];

                double c = u1.x * u2.x + u1.y * u2.y;
                if (c > 1.0) c = 1.0;
                else if (c < -1.0) c = -1.0;

                double s = u1.x * u2.y - u1.y * u2.x;
                double absS = Math.Abs(s);

                // Skip 180-degree hairpin spikes or turns below MinTurnAngleDegrees.
                if (1.0 + c <= 1e-12)
                    continue;

                bool belowMin = MinTurnAngleDegrees == 0.0
                    ? (absS == 0.0 && c > 0.0)
                    : (MinTurnAngleDegrees < 90.0 ? (c > 0.0 && absS < sinMin) : (c > cosMin));
                if (belowMin || absS == 0.0)
                    continue;

                active[i] = true;
                cosTurn[i] = c;
                crossTurn[i] = s;
                absSinTurn[i] = absS;
                dWant[i] = Radius * (absS / (1.0 + c));
            }

            var cornerScale = new double[n];
            for (int i = 0; i < n; ++i)
                cornerScale[i] = 1.0;

            if (ClampRadiusPerEdge) {
                for (int e = 0; e < n; ++e) {
                    int j = (e + 1) % n;
                    double sum = dWant[e] + dWant[j];
                    double maxSum = 0.98 * edgeLen[e];
                    if (sum > maxSum) {
                        double sc = maxSum / sum;
                        if (sc < cornerScale[e]) cornerScale[e] = sc;
                        if (sc < cornerScale[j]) cornerScale[j] = sc;
                    }
                }
            }

            var outVerts = new List<Vector2d>(n * (ArcSegments + 1));
            for (int i = 0; i < n; ++i) {
                if (!active[i]) {
                    outVerts.Add(cleaned[i]);
                    continue;
                }

                double scale = cornerScale[i];
                if (scale < 1.0)
                    clampedCount++;

                double d = dWant[i] * scale;
                if (!(d > 0.0)) {
                    outVerts.Add(cleaned[i]);
                    continue;
                }

                double c = cosTurn[i];
                double s = crossTurn[i];
                double absS = absSinTurn[i];
                double r = d * ((1.0 + c) / absS);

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
                outVerts.Add(pCorner - d * u1);
                for (int k = 1; k < ArcSegments; ++k) {
                    double phi = theta * ((double)k / ArcSegments);
                    double cp = CoreMath.Cos(phi);
                    double sp = CoreMath.Sin(phi);
                    Vector2d offset = oRel + r * (cp * ex + sp * ey);
                    outVerts.Add(pCorner + offset);
                }
                outVerts.Add(pCorner + d * u2);
            }

            filleted = new Polygon2d(outVerts);
            error = string.Empty;
            return true;
        }

        static bool SamePoint(Vector2d a, Vector2d b) => a.x == b.x && a.y == b.y;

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
    }
}
