// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#nullable enable

using System;
using System.Collections.Generic;
using System.Threading;
using g3;

namespace gs
{
    /// <summary>
    /// Smart-terrain edge zone classification based on the 2D outward edge normal's Y component.
    /// </summary>
    public enum EdgeZoneKind
    {
        /// <summary> Upward-facing surface (<c>ny &gt;= TopMinNormalY</c>, e.g. grass). Face group <c>1</c>. </summary>
        Top = 0,
        /// <summary> Lateral wall (<c>BottomMaxNormalY &lt; ny &lt; TopMinNormalY</c>, e.g. cliff). Face group <c>2</c>. </summary>
        Side = 1,
        /// <summary> Downward-facing overhang or cave ceiling (<c>ny &lt;= BottomMaxNormalY</c>). Face group <c>3</c>. </summary>
        Bottom = 2
    }

    /// <summary>
    /// Outcome status of 2D ribbon and skirt mesh generators (<see cref="PolygonEdgeRibbon2d"/> and <see cref="FeatheredSkirt2d"/>).
    /// </summary>
    public enum RibbonStatus
    {
        /// <summary> <c>Compute()</c> has not been called yet. </summary>
        NotComputed = 0,
        /// <summary> Mesh generated successfully. </summary>
        Success = 1,
        /// <summary> Input polygon or options are invalid. </summary>
        InvalidInput = 2,
        /// <summary> Computation was cancelled via <see cref="CancellationToken"/>. </summary>
        Cancelled = 3
    }

    /// <summary>
    /// Generates normal-classified edge trim ribbons (<see cref="EdgeZoneKind.Top"/>, <see cref="EdgeZoneKind.Side"/>,
    /// <see cref="EdgeZoneKind.Bottom"/>) around a 2D <see cref="Polygon2d"/> or <see cref="GeneralPolygon2d"/>.
    /// <para>
    /// Assumes counter-clockwise outer ring and clockwise hole rings so that <c>(dy, -dx) / L</c> points outward from the solid
    /// (outward into empty space on the outer boundary, and inward into cave holes on hole boundaries).
    /// Consecutive edges of the same zone (including wrap-around across vertex 0) are merged into continuous quad strips
    /// in the XY plane (<c>z = 0</c>, <c>+Z</c> CCW triangles), with continuous arc-length UVs, miter limit beveling,
    /// per-zone triangle groups (<c>1</c> = Top, <c>2</c> = Side, <c>3</c> = Bottom), and vertex colors encoding
    /// <c>(zoneId / 2f, v, 1f)</c>.
    /// </para>
    /// </summary>
    public sealed class PolygonEdgeRibbon2d
    {
        /// <summary> Single polygon boundary (mutually exclusive with <see cref="GeneralPolygon"/>). </summary>
        public Polygon2d? Polygon;

        /// <summary> Polygon with outer boundary and optional holes (mutually exclusive with <see cref="Polygon"/>). </summary>
        public GeneralPolygon2d? GeneralPolygon;

        /// <summary> Width of ribbon extending along the outward normal (must be finite and &gt;= 0). </summary>
        public double OuterWidth = 0.25;

        /// <summary> Width of ribbon extending along the inward normal (must be finite and &gt;= 0). </summary>
        public double InnerWidth = 0.25;

        /// <summary> Minimum outward normal Y component classified as <see cref="EdgeZoneKind.Top"/>. </summary>
        public double TopMinNormalY = 0.5;

        /// <summary> Maximum outward normal Y component classified as <see cref="EdgeZoneKind.Bottom"/>. </summary>
        public double BottomMaxNormalY = -0.5;

        /// <summary> Maximum miter extension factor (<c>&gt;= 1.0</c>); sharper corners are beveled cleanly. </summary>
        public double MiterLimit = 2.0;

        /// <summary> Multiplier mapping boundary arc length to the U texture coordinate (<c>&gt;= 0</c>). </summary>
        public double UvScale = 1.0;

        /// <summary> Whether to generate edge ribbons around holes of <see cref="GeneralPolygon"/>. </summary>
        public bool IncludeHoles = true;

        /// <summary> Optional cancellation token checked during ribbon construction. </summary>
        public CancellationToken Cancellation = default;

        /// <summary> Outcome status of the most recent <see cref="Compute"/> call. </summary>
        public RibbonStatus Status { get; private set; } = RibbonStatus.NotComputed;

        /// <summary> Diagnostic message when <see cref="Status"/> is not <see cref="RibbonStatus.Success"/>. </summary>
        public string Error { get; private set; } = string.Empty;

        /// <summary> Generated ribbon mesh in the XY plane (<c>z = 0</c>) with normals, UVs, colors, and triangle groups. </summary>
        public DMesh3? Result { get; private set; }

        /// <summary> Number of contiguous zone runs emitted across all processed rings. </summary>
        public int RunCount { get; private set; }

        /// <summary>
        /// Builds the classified edge ribbon mesh. Reusable across multiple calls on the same instance.
        /// </summary>
        /// <returns>True if <see cref="Status"/> is <see cref="RibbonStatus.Success"/>; false otherwise.</returns>
        public bool Compute()
        {
            Status = RibbonStatus.NotComputed;
            Error = string.Empty;
            Result = null;
            RunCount = 0;

            if (Cancellation.IsCancellationRequested)
                return Cancelled();

            if ((Polygon == null && GeneralPolygon == null) ||
                (Polygon != null && GeneralPolygon != null)) {
                return Fail("Set either Polygon or GeneralPolygon (exclusively).");
            }
            if (!(OuterWidth >= 0.0) || double.IsInfinity(OuterWidth))
                return Fail("OuterWidth must be finite and non-negative.");
            if (!(InnerWidth >= 0.0) || double.IsInfinity(InnerWidth))
                return Fail("InnerWidth must be finite and non-negative.");
            if (!(OuterWidth + InnerWidth > 0.0))
                return Fail("OuterWidth + InnerWidth must be positive.");
            if (!(TopMinNormalY >= -1.0 && TopMinNormalY <= 1.0))
                return Fail("TopMinNormalY must be finite and in [-1, 1].");
            if (!(BottomMaxNormalY >= -1.0 && BottomMaxNormalY <= 1.0))
                return Fail("BottomMaxNormalY must be finite and in [-1, 1].");
            if (BottomMaxNormalY > TopMinNormalY)
                return Fail("BottomMaxNormalY must be less than or equal to TopMinNormalY.");
            if (!(MiterLimit >= 1.0) || double.IsInfinity(MiterLimit))
                return Fail("MiterLimit must be finite and at least 1.0.");
            if (!(UvScale >= 0.0) || double.IsInfinity(UvScale))
                return Fail("UvScale must be finite and non-negative.");

            var rings = new List<List<Vector2d>>();
            if (Polygon != null) {
                if (!CleanRing(Polygon, out List<Vector2d>? cleaned, out string err))
                    return Fail(err);
                rings.Add(cleaned!);
            } else {
                GeneralPolygon2d gp = GeneralPolygon!;
                if (gp.Outer == null)
                    return Fail("GeneralPolygon.Outer must not be null.");
                if (!CleanRing(gp.Outer, out List<Vector2d>? outerClean, out string outerErr))
                    return Fail("Outer ring: " + outerErr);
                rings.Add(outerClean!);
                if (IncludeHoles) {
                    for (int h = 0; h < gp.Holes.Count; ++h) {
                        Polygon2d hole = gp.Holes[h];
                        if (hole == null)
                            return Fail($"Hole {h} is null.");
                        if (!CleanRing(hole, out List<Vector2d>? holeClean, out string holeErr))
                            return Fail($"Hole {h}: " + holeErr);
                        rings.Add(holeClean!);
                    }
                }
            }

            var mesh = new DMesh3(bWantNormals: true, bWantColors: true, bWantUVs: true, bWantTriGroups: true);
            int totalRuns = 0;

            for (int r = 0; r < rings.Count; ++r) {
                if (Cancellation.IsCancellationRequested)
                    return Cancelled();

                List<Vector2d> pts = rings[r];
                int n = pts.Count;
                var tangents = new Vector2d[n];
                var normals = new Vector2d[n];
                var lengths = new double[n];
                var zones = new EdgeZoneKind[n];

                for (int e = 0; e < n; ++e) {
                    Vector2d diff = pts[(e + 1) % n] - pts[e];
                    double len = SafeLength(diff);
                    if (!(len > 0.0) || double.IsInfinity(len))
                        return Fail($"Ring {r} edge {e} has zero length or overflows double range.");
                    Vector2d t = new Vector2d(diff.x / len, diff.y / len);
                    Vector2d norm = new Vector2d(t.y, -t.x);
                    lengths[e] = len;
                    tangents[e] = t;
                    normals[e] = norm;
                    zones[e] = ClassifyZone(norm.y);
                }

                // Locate first zone transition so wrap-around edges merge into one run.
                int startEdge = -1;
                for (int e = 0; e < n; ++e) {
                    int prev = (e - 1 + n) % n;
                    if (zones[e] != zones[prev]) {
                        startEdge = e;
                        break;
                    }
                }

                if (startEdge == -1) {
                    // Single closed run covering the entire ring.
                    var allEdges = new int[n];
                    for (int i = 0; i < n; ++i)
                        allEdges[i] = i;
                    EdgeZoneKind z = zones[0];
                    var colorInner = new Vector3f((int)z / 2.0f, 0.0f, 1.0f);
                    var colorOuter = new Vector3f((int)z / 2.0f, 1.0f, 1.0f);
                    EmitRun(
                        mesh, pts, tangents, normals, lengths, allEdges, isClosed: true,
                        InnerWidth, OuterWidth, MiterLimit, UvScale,
                        groupId: (int)z + 1, colorInner, colorOuter,
                        innerV: 0.0f, outerV: 1.0f, Cancellation, out _, out bool cancelled);
                    if (cancelled)
                        return Cancelled();
                    totalRuns++;
                } else {
                    int cursor = 0;
                    while (cursor < n) {
                        int first = (startEdge + cursor) % n;
                        EdgeZoneKind z = zones[first];
                        int runLen = 1;
                        while (cursor + runLen < n && zones[(startEdge + cursor + runLen) % n] == z)
                            runLen++;

                        var runEdges = new int[runLen];
                        for (int k = 0; k < runLen; ++k)
                            runEdges[k] = (startEdge + cursor + k) % n;

                        var colorInner = new Vector3f((int)z / 2.0f, 0.0f, 1.0f);
                        var colorOuter = new Vector3f((int)z / 2.0f, 1.0f, 1.0f);
                        EmitRun(
                            mesh, pts, tangents, normals, lengths, runEdges, isClosed: false,
                            InnerWidth, OuterWidth, MiterLimit, UvScale,
                            groupId: (int)z + 1, colorInner, colorOuter,
                            innerV: 0.0f, outerV: 1.0f, Cancellation, out _, out bool cancelled);
                        if (cancelled)
                            return Cancelled();

                        totalRuns++;
                        cursor += runLen;
                    }
                }
            }

            Result = mesh;
            RunCount = totalRuns;
            Status = RibbonStatus.Success;
            return true;
        }

        EdgeZoneKind ClassifyZone(double ny)
        {
            if (ny >= TopMinNormalY)
                return EdgeZoneKind.Top;
            if (ny <= BottomMaxNormalY)
                return EdgeZoneKind.Bottom;
            return EdgeZoneKind.Side;
        }

        bool Fail(string message)
        {
            Status = RibbonStatus.InvalidInput;
            Error = message;
            Result = null;
            RunCount = 0;
            return false;
        }

        bool Cancelled()
        {
            Status = RibbonStatus.Cancelled;
            Error = "Operation cancelled.";
            Result = null;
            RunCount = 0;
            return false;
        }

        internal static bool CleanRing(Polygon2d ring, out List<Vector2d>? cleaned, out string error)
        {
            cleaned = null;
            int rawN = ring.VertexCount;
            if (rawN < 3) {
                error = "Ring must have at least 3 vertices.";
                return false;
            }
            var list = new List<Vector2d>(rawN);
            for (int i = 0; i < rawN; ++i) {
                Vector2d v = ring[i];
                if (!v.IsFinite) {
                    error = $"Vertex {i} is not finite.";
                    return false;
                }
                if (list.Count == 0 || list[list.Count - 1].x != v.x || list[list.Count - 1].y != v.y)
                    list.Add(v);
            }
            while (list.Count > 1 && list[list.Count - 1].x == list[0].x && list[list.Count - 1].y == list[0].y)
                list.RemoveAt(list.Count - 1);

            if (list.Count < 3) {
                error = "Ring must have at least 3 distinct consecutive vertices.";
                return false;
            }
            cleaned = list;
            error = string.Empty;
            return true;
        }

        internal static void EmitRun(
            DMesh3 mesh,
            List<Vector2d> pts,
            Vector2d[] tangents,
            Vector2d[] normals,
            double[] lengths,
            int[] runEdges,
            bool isClosed,
            double innerWidth,
            double outerWidth,
            double miterLimit,
            double uvScale,
            int groupId,
            Vector3f colorInner,
            Vector3f colorOuter,
            float innerV,
            float outerV,
            CancellationToken cancellation,
            out int trianglesAdded,
            out bool cancelled)
        {
            trianglesAdded = 0;
            cancelled = false;
            int kCount = runEdges.Length;
            int nRing = pts.Count;

            int prevInnerId = -1;
            int prevOuterId = -1;
            double arcLen = 0.0;

            // Start station (k = 0)
            int e0 = runEdges[0];
            Vector2d p0 = pts[e0];
            if (!isClosed) {
                Vector2d n0 = normals[e0];
                Vector2d i0 = p0 - innerWidth * n0;
                Vector2d o0 = p0 + outerWidth * n0;
                prevInnerId = AppendRibbonVertex(mesh, i0, colorInner, 0.0f, innerV);
                prevOuterId = AppendRibbonVertex(mesh, o0, colorOuter, 0.0f, outerV);
            } else {
                int ePrev = runEdges[kCount - 1];
                ComputeJoin(
                    p0,
                    tangents[ePrev], normals[ePrev], lengths[ePrev],
                    tangents[e0], normals[e0], lengths[e0],
                    innerWidth, outerWidth, miterLimit,
                    out _, out _,
                    out Vector2d iAfter, out Vector2d oAfter,
                    out _);
                prevInnerId = AppendRibbonVertex(mesh, iAfter, colorInner, 0.0f, innerV);
                prevOuterId = AppendRibbonVertex(mesh, oAfter, colorOuter, 0.0f, outerV);
            }

            // Interior stations (1 .. kCount - 1) and closing station (kCount)
            for (int k = 0; k < kCount; ++k) {
                if (cancellation.IsCancellationRequested) {
                    cancelled = true;
                    return;
                }

                int eCurr = runEdges[k];
                arcLen += lengths[eCurr];
                float u = (float)(arcLen * uvScale);
                int vNextIdx = (eCurr + 1) % nRing;
                Vector2d pNext = pts[vNextIdx];

                bool isLast = (k == kCount - 1);
                if (isLast && !isClosed) {
                    Vector2d nEnd = normals[eCurr];
                    Vector2d iEnd = pNext - innerWidth * nEnd;
                    Vector2d oEnd = pNext + outerWidth * nEnd;
                    int nextInnerId = AppendRibbonVertex(mesh, iEnd, colorInner, u, innerV);
                    int nextOuterId = AppendRibbonVertex(mesh, oEnd, colorOuter, u, outerV);
                    trianglesAdded += AppendQuad(mesh, prevInnerId, prevOuterId, nextOuterId, nextInnerId, groupId);
                    break;
                }

                int eNext = isLast ? runEdges[0] : runEdges[k + 1];
                ComputeJoin(
                    pNext,
                    tangents[eCurr], normals[eCurr], lengths[eCurr],
                    tangents[eNext], normals[eNext], lengths[eNext],
                    innerWidth, outerWidth, miterLimit,
                    out Vector2d iBefore, out Vector2d oBefore,
                    out Vector2d iAfter, out Vector2d oAfter,
                    out int bevelKind);

                if (bevelKind == 0) {
                    int nextInnerId = AppendRibbonVertex(mesh, iBefore, colorInner, u, innerV);
                    int nextOuterId = AppendRibbonVertex(mesh, oBefore, colorOuter, u, outerV);
                    trianglesAdded += AppendQuad(mesh, prevInnerId, prevOuterId, nextOuterId, nextInnerId, groupId);
                    prevInnerId = nextInnerId;
                    prevOuterId = nextOuterId;
                } else if (bevelKind > 0) {
                    // Convex bevel on outer side: shared inner vertex, two outer vertices (oBefore, oAfter).
                    int nextInnerId = AppendRibbonVertex(mesh, iBefore, colorInner, u, innerV);
                    int nextOuterA = AppendRibbonVertex(mesh, oBefore, colorOuter, u, outerV);
                    trianglesAdded += AppendQuad(mesh, prevInnerId, prevOuterId, nextOuterA, nextInnerId, groupId);

                    if (outerWidth > 0.0) {
                        int nextOuterB = AppendRibbonVertex(mesh, oAfter, colorOuter, u, outerV);
                        if (AppendCheckedTriangle(mesh, nextInnerId, nextOuterA, nextOuterB, groupId))
                            trianglesAdded++;
                        prevInnerId = nextInnerId;
                        prevOuterId = nextOuterB;
                    } else {
                        prevInnerId = nextInnerId;
                        prevOuterId = nextOuterA;
                    }
                } else {
                    // Reflex bevel on inner side: shared outer vertex, two inner vertices (iBefore, iAfter).
                    int nextOuterId = AppendRibbonVertex(mesh, oBefore, colorOuter, u, outerV);
                    int nextInnerA = AppendRibbonVertex(mesh, iBefore, colorInner, u, innerV);
                    trianglesAdded += AppendQuad(mesh, prevInnerId, prevOuterId, nextOuterId, nextInnerA, groupId);

                    if (innerWidth > 0.0) {
                        int nextInnerB = AppendRibbonVertex(mesh, iAfter, colorInner, u, innerV);
                        if (AppendCheckedTriangle(mesh, nextInnerA, nextOuterId, nextInnerB, groupId))
                            trianglesAdded++;
                        prevInnerId = nextInnerB;
                        prevOuterId = nextOuterId;
                    } else {
                        prevInnerId = nextInnerA;
                        prevOuterId = nextOuterId;
                    }
                }
            }
        }

        // bevelKind: 0 = single miter pair, +1 = convex outer bevel (oBefore -> oAfter), -1 = reflex inner bevel (iBefore -> iAfter)
        static void ComputeJoin(
            Vector2d p,
            Vector2d t0,
            Vector2d n0,
            double l0,
            Vector2d t1,
            Vector2d n1,
            double l1,
            double innerWidth,
            double outerWidth,
            double miterLimit,
            out Vector2d iBefore,
            out Vector2d oBefore,
            out Vector2d iAfter,
            out Vector2d oAfter,
            out int bevelKind)
        {
            Vector2d bis = n0 + n1;
            double bisLen = SafeLength(bis);
            double cross = n0.x * n1.y - n0.y * n1.x;
            double dot = n0.x * n1.x + n0.y * n1.y;
            double minEdge = Math.Min(l0, l1);

            if (bisLen > 0.0 && dot > -1.0 + 1e-12) {
                Vector2d bHat = new Vector2d(bis.x / bisLen, bis.y / bisLen);
                double d = bHat.x * n0.x + bHat.y * n0.y;
                if (d > 1.0) d = 1.0;
                double miterFactor = 1.0 / d;
                double sinHalf = Math.Sqrt(Math.Max(0.0, 1.0 - d * d));

                if (miterFactor <= miterLimit) {
                    double sOut = outerWidth * miterFactor;
                    double sIn = innerWidth * miterFactor;
                    if (sinHalf > 0.0) {
                        double maxProj = 0.45 * minEdge / sinHalf;
                        if (cross >= 0.0 && sIn > maxProj)
                            sIn = maxProj;
                        else if (cross < 0.0 && sOut > maxProj)
                            sOut = maxProj;
                    }
                    Vector2d iPt = p - sIn * bHat;
                    Vector2d oPt = p + sOut * bHat;
                    iBefore = iAfter = iPt;
                    oBefore = oAfter = oPt;
                    bevelKind = 0;
                    return;
                }

                // Miter exceeds limit: bevel on the diverging side and clamp miter on the converging side.
                double capDistFactor = miterLimit;
                if (cross >= 0.0) {
                    double sIn = innerWidth * capDistFactor;
                    if (sinHalf > 0.0) {
                        double maxProj = 0.45 * minEdge / sinHalf;
                        if (sIn > maxProj) sIn = maxProj;
                    }
                    Vector2d iPt = p - sIn * bHat;
                    double lambda = sinHalf > 0.0 ? outerWidth * (capDistFactor - d) / sinHalf : 0.0;
                    iBefore = iAfter = iPt;
                    oBefore = p + outerWidth * n0 + lambda * t0;
                    oAfter = p + outerWidth * n1 - lambda * t1;
                    bevelKind = 1;
                    return;
                } else {
                    double sOut = outerWidth * capDistFactor;
                    if (sinHalf > 0.0) {
                        double maxProj = 0.45 * minEdge / sinHalf;
                        if (sOut > maxProj) sOut = maxProj;
                    }
                    Vector2d oPt = p + sOut * bHat;
                    double lambda = sinHalf > 0.0 ? innerWidth * (capDistFactor - d) / sinHalf : 0.0;
                    oBefore = oAfter = oPt;
                    iBefore = p - innerWidth * n0 + lambda * t0;
                    iAfter = p - innerWidth * n1 - lambda * t1;
                    bevelKind = -1;
                    return;
                }
            }

            // 180-degree spike fallback: square off along t0 at MiterLimit.
            double spikeOut = outerWidth * miterLimit;
            iBefore = iAfter = p;
            oBefore = p + outerWidth * n0 + spikeOut * t0;
            oAfter = p + outerWidth * n1 + spikeOut * t0;
            bevelKind = 1;
        }

        static int AppendRibbonVertex(DMesh3 mesh, Vector2d pos, Vector3f color, float u, float v)
        {
            var info = new NewVertexInfo {
                v = new Vector3d(pos.x, pos.y, 0.0),
                n = Vector3f.AxisZ,
                c = color,
                uv = new Vector2f(u, v),
                bHaveN = true,
                bHaveC = true,
                bHaveUV = true
            };
            return mesh.AppendVertex(info);
        }

        static int AppendQuad(DMesh3 mesh, int i0, int o0, int o1, int i1, int groupId)
        {
            int count = 0;
            if (AppendCheckedTriangle(mesh, i0, o0, o1, groupId))
                count++;
            if (AppendCheckedTriangle(mesh, i0, o1, i1, groupId))
                count++;
            return count;
        }

        internal static bool AppendCheckedTriangle(DMesh3 mesh, int a, int b, int c, int groupId)
        {
            Vector3d pa = mesh.GetVertex(a);
            Vector3d pb = mesh.GetVertex(b);
            Vector3d pc = mesh.GetVertex(c);
            double area2 = (pb.x - pa.x) * (pc.y - pa.y) - (pb.y - pa.y) * (pc.x - pa.x);
            if (!(area2 > 0.0))
                return false;
            return mesh.AppendTriangle(a, b, c, groupId) >= 0;
        }

        internal static double SafeLength(Vector2d v)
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
