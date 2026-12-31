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
        /// <summary> Input polygon, options, or UV/coordinate range are invalid. </summary>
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
    /// in the XY plane (<c>z = 0</c>, <c>+Z</c> CCW triangles) with butt ends at zone transitions, continuous arc-length
    /// <c>float</c> UVs, miter limit beveling, symmetric squared-off caps at 180-degree spikes, per-zone triangle groups
    /// (<c>1</c> = Top, <c>2</c> = Side, <c>3</c> = Bottom), and vertex colors encoding <c>(zoneId / 2f, v, 1f)</c>.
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

        /// <summary> Multiplier mapping boundary arc length to the single-precision <c>float</c> U coordinate (<c>&gt;= 0</c>). </summary>
        public double UvScale = 1.0;

        /// <summary> Whether to generate edge ribbons around holes of <see cref="GeneralPolygon"/>. </summary>
        public bool IncludeHoles = true;

        /// <summary> Optional cancellation token checked during ribbon construction. </summary>
        public CancellationToken Cancellation = default;

        internal Action? OnStepForTests;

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
            if (!(OuterWidth >= 0.0) || !MathUtil.IsFinite(OuterWidth))
                return Fail("OuterWidth must be finite and non-negative.");
            if (!(InnerWidth >= 0.0) || !MathUtil.IsFinite(InnerWidth))
                return Fail("InnerWidth must be finite and non-negative.");
            if (!(OuterWidth > 0.0 || InnerWidth > 0.0))
                return Fail("At least one of OuterWidth or InnerWidth must be positive.");
            if (!(TopMinNormalY >= -1.0 && TopMinNormalY <= 1.0))
                return Fail("TopMinNormalY must be finite and in [-1, 1].");
            if (!(BottomMaxNormalY >= -1.0 && BottomMaxNormalY <= 1.0))
                return Fail("BottomMaxNormalY must be finite and in [-1, 1].");
            if (BottomMaxNormalY > TopMinNormalY)
                return Fail("BottomMaxNormalY must be less than or equal to TopMinNormalY.");
            if (!(MiterLimit >= 1.0) || !MathUtil.IsFinite(MiterLimit))
                return Fail("MiterLimit must be finite and at least 1.0.");
            if (!(UvScale >= 0.0) || !MathUtil.IsFinite(UvScale))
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
                    double len = CatmullRomCurve2.SafeLength(diff);
                    if (!(len > 0.0) || !MathUtil.IsFinite(len))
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
                        innerV: 0.0f, outerV: 1.0f, Cancellation, OnStepForTests,
                        out _, out bool cancelled, out string runErr);
                    if (cancelled)
                        return Cancelled();
                    if (runErr.Length > 0)
                        return Fail(runErr);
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
                            innerV: 0.0f, outerV: 1.0f, Cancellation, OnStepForTests,
                            out _, out bool cancelled, out string runErr);
                        if (cancelled)
                            return Cancelled();
                        if (runErr.Length > 0)
                            return Fail(runErr);

                        totalRuns++;
                        cursor += runLen;
                    }
                }
            }

            if (mesh.TriangleCount == 0)
                return Fail("Ribbon generation produced zero valid triangles.");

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
            Action? onStep,
            out int trianglesAdded,
            out bool cancelled,
            out string error)
        {
            trianglesAdded = 0;
            cancelled = false;
            error = string.Empty;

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
                if (!TryAppendRibbonVertex(mesh, i0, colorInner, 0.0f, innerV, out prevInnerId, out error) ||
                    !TryAppendRibbonVertex(mesh, o0, colorOuter, 0.0f, outerV, out prevOuterId, out error))
                    return;
            } else {
                int ePrev = runEdges[kCount - 1];
                if (!ComputeJoin(
                    p0,
                    tangents[ePrev], normals[ePrev], lengths[ePrev],
                    tangents[e0], normals[e0], lengths[e0],
                    innerWidth, outerWidth, miterLimit,
                    out _, out _,
                    out Vector2d iAfter, out Vector2d oAfter,
                    out _, out error))
                    return;
                if (!TryAppendRibbonVertex(mesh, iAfter, colorInner, 0.0f, innerV, out prevInnerId, out error) ||
                    !TryAppendRibbonVertex(mesh, oAfter, colorOuter, 0.0f, outerV, out prevOuterId, out error))
                    return;
            }

            // Interior stations (1 .. kCount - 1) and closing station (kCount)
            for (int k = 0; k < kCount; ++k) {
                onStep?.Invoke();
                if (cancellation.IsCancellationRequested) {
                    cancelled = true;
                    return;
                }

                int eCurr = runEdges[k];
                double nextArc = arcLen + lengths[eCurr];
                double uDouble = nextArc * uvScale;
                float u = (float)uDouble;
                if (!MathUtil.IsFinite(nextArc) || !MathUtil.IsFinite(uDouble) || !MathUtil.IsFinite(u)) {
                    error = "Ribbon arc length or UV coordinate overflows finite float range.";
                    return;
                }
                arcLen = nextArc;

                int vNextIdx = (eCurr + 1) % nRing;
                Vector2d pNext = pts[vNextIdx];

                bool isLast = (k == kCount - 1);
                if (isLast && !isClosed) {
                    Vector2d nEnd = normals[eCurr];
                    Vector2d iEnd = pNext - innerWidth * nEnd;
                    Vector2d oEnd = pNext + outerWidth * nEnd;
                    if (!TryAppendRibbonVertex(mesh, iEnd, colorInner, u, innerV, out int nextInnerId, out error) ||
                        !TryAppendRibbonVertex(mesh, oEnd, colorOuter, u, outerV, out int nextOuterId, out error))
                        return;
                    if (!TryAppendQuad(mesh, prevInnerId, prevOuterId, nextOuterId, nextInnerId, groupId, out int quadTris, out error))
                        return;
                    trianglesAdded += quadTris;
                    break;
                }

                int eNext = isLast ? runEdges[0] : runEdges[k + 1];
                if (!ComputeJoin(
                    pNext,
                    tangents[eCurr], normals[eCurr], lengths[eCurr],
                    tangents[eNext], normals[eNext], lengths[eNext],
                    innerWidth, outerWidth, miterLimit,
                    out Vector2d iBefore, out Vector2d oBefore,
                    out Vector2d iAfter, out Vector2d oAfter,
                    out int bevelKind, out error))
                    return;

                if (bevelKind == 0) {
                    if (!TryAppendRibbonVertex(mesh, iBefore, colorInner, u, innerV, out int nextInnerId, out error) ||
                        !TryAppendRibbonVertex(mesh, oBefore, colorOuter, u, outerV, out int nextOuterId, out error))
                        return;
                    if (!TryAppendQuad(mesh, prevInnerId, prevOuterId, nextOuterId, nextInnerId, groupId, out int quadTris, out error))
                        return;
                    trianglesAdded += quadTris;
                    prevInnerId = nextInnerId;
                    prevOuterId = nextOuterId;
                } else if (bevelKind == 1) {
                    // Convex bevel on outer side: shared inner vertex, two outer vertices (oBefore, oAfter).
                    if (!TryAppendRibbonVertex(mesh, iBefore, colorInner, u, innerV, out int nextInnerId, out error) ||
                        !TryAppendRibbonVertex(mesh, oBefore, colorOuter, u, outerV, out int nextOuterA, out error))
                        return;
                    if (!TryAppendQuad(mesh, prevInnerId, prevOuterId, nextOuterA, nextInnerId, groupId, out int quadTris, out error))
                        return;
                    trianglesAdded += quadTris;

                    if (outerWidth > 0.0) {
                        if (!TryAppendRibbonVertex(mesh, oAfter, colorOuter, u, outerV, out int nextOuterB, out error))
                            return;
                        if (!TryAppendCheckedTriangle(mesh, nextInnerId, nextOuterA, nextOuterB, groupId, out bool added, out error))
                            return;
                        if (added)
                            trianglesAdded++;
                        prevInnerId = nextInnerId;
                        prevOuterId = nextOuterB;
                    } else {
                        prevInnerId = nextInnerId;
                        prevOuterId = nextOuterA;
                    }
                } else if (bevelKind == -1) {
                    // Reflex bevel on inner side: shared outer vertex, two inner vertices (iBefore, iAfter).
                    if (!TryAppendRibbonVertex(mesh, oBefore, colorOuter, u, outerV, out int nextOuterId, out error) ||
                        !TryAppendRibbonVertex(mesh, iBefore, colorInner, u, innerV, out int nextInnerA, out error))
                        return;
                    if (!TryAppendQuad(mesh, prevInnerId, prevOuterId, nextOuterId, nextInnerA, groupId, out int quadTris, out error))
                        return;
                    trianglesAdded += quadTris;

                    if (innerWidth > 0.0) {
                        if (!TryAppendRibbonVertex(mesh, iAfter, colorInner, u, innerV, out int nextInnerB, out error))
                            return;
                        if (!TryAppendCheckedTriangle(mesh, nextInnerA, nextOuterId, nextInnerB, groupId, out bool added, out error))
                            return;
                        if (added)
                            trianglesAdded++;
                        prevInnerId = nextInnerB;
                        prevOuterId = nextOuterId;
                    } else {
                        prevInnerId = nextInnerA;
                        prevOuterId = nextOuterId;
                    }
                } else {
                    // bevelKind == 2: 180-degree spike square-off split cap (symmetric on both edges, zero overshoot).
                    if (!TryAppendRibbonVertex(mesh, iBefore, colorInner, u, innerV, out int nextInnerA, out error) ||
                        !TryAppendRibbonVertex(mesh, oBefore, colorOuter, u, outerV, out int nextOuterA, out error))
                        return;
                    if (!TryAppendQuad(mesh, prevInnerId, prevOuterId, nextOuterA, nextInnerA, groupId, out int quadTris, out error))
                        return;
                    trianglesAdded += quadTris;

                    if (!isLast) {
                        if (!TryAppendRibbonVertex(mesh, iAfter, colorInner, u, innerV, out prevInnerId, out error) ||
                            !TryAppendRibbonVertex(mesh, oAfter, colorOuter, u, outerV, out prevOuterId, out error))
                            return;
                    }
                }
            }
        }

        // bevelKind: 0 = single miter pair, +1 = convex outer bevel, -1 = reflex inner bevel, 2 = 180-deg square split cap
        static bool ComputeJoin(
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
            out int bevelKind,
            out string error)
        {
            error = string.Empty;
            Vector2d bis = n0 + n1;
            double bisLen = CatmullRomCurve2.SafeLength(bis);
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
                    if (!MathUtil.IsFinite(sOut) || !MathUtil.IsFinite(sIn)) {
                        iBefore = oBefore = iAfter = oAfter = Vector2d.Zero;
                        bevelKind = 0;
                        error = "Miter offset overflows finite double range.";
                        return false;
                    }
                    if (sinHalf > 0.0) {
                        double maxProj = 0.45 * minEdge / sinHalf;
                        if (cross >= 0.0 && sIn > maxProj)
                            sIn = maxProj;
                        else if (cross < 0.0 && sOut > maxProj)
                            sOut = maxProj;
                    }
                    Vector2d iPt = p - sIn * bHat;
                    Vector2d oPt = p + sOut * bHat;
                    if (!iPt.IsFinite || !oPt.IsFinite) {
                        iBefore = oBefore = iAfter = oAfter = Vector2d.Zero;
                        bevelKind = 0;
                        error = "Mitered join position overflows finite double range.";
                        return false;
                    }
                    iBefore = iAfter = iPt;
                    oBefore = oAfter = oPt;
                    bevelKind = 0;
                    return true;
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
                }
                if (!iBefore.IsFinite || !oBefore.IsFinite || !iAfter.IsFinite || !oAfter.IsFinite) {
                    error = "Beveled join position overflows finite double range.";
                    return false;
                }
                return true;
            }

            // 180-degree spike: symmetric squared-off split cap along n0 and n1 preserving both widths.
            iBefore = p - innerWidth * n0;
            oBefore = p + outerWidth * n0;
            iAfter = p - innerWidth * n1;
            oAfter = p + outerWidth * n1;
            bevelKind = 2;
            if (!iBefore.IsFinite || !oBefore.IsFinite || !iAfter.IsFinite || !oAfter.IsFinite) {
                error = "180-degree cap position overflows finite double range.";
                return false;
            }
            return true;
        }

        static bool TryAppendRibbonVertex(
            DMesh3 mesh,
            Vector2d pos,
            Vector3f color,
            float u,
            float v,
            out int vertexId,
            out string error)
        {
            if (!pos.IsFinite || !MathUtil.IsFinite(u) || !MathUtil.IsFinite(v)) {
                vertexId = -1;
                error = "Ribbon vertex position or UV overflows finite range.";
                return false;
            }
            var info = new NewVertexInfo {
                v = new Vector3d(pos.x, pos.y, 0.0),
                n = Vector3f.AxisZ,
                c = color,
                uv = new Vector2f(u, v),
                bHaveN = true,
                bHaveC = true,
                bHaveUV = true
            };
            vertexId = mesh.AppendVertex(info);
            error = string.Empty;
            return true;
        }

        static bool TryAppendQuad(
            DMesh3 mesh,
            int i0,
            int o0,
            int o1,
            int i1,
            int groupId,
            out int addedCount,
            out string error)
        {
            addedCount = 0;
            if (!TryAppendCheckedTriangle(mesh, i0, o0, o1, groupId, out bool a0, out error))
                return false;
            if (a0) addedCount++;
            if (!TryAppendCheckedTriangle(mesh, i0, o1, i1, groupId, out bool a1, out error))
                return false;
            if (a1) addedCount++;
            return true;
        }

        internal static bool TryAppendCheckedTriangle(
            DMesh3 mesh,
            int a,
            int b,
            int c,
            int groupId,
            out bool added,
            out string error)
        {
            added = false;
            Vector3d pa = mesh.GetVertex(a);
            Vector3d pb = mesh.GetVertex(b);
            Vector3d pc = mesh.GetVertex(c);
            if (!pa.IsFinite || !pb.IsFinite || !pc.IsFinite) {
                error = "Triangle vertex is not finite.";
                return false;
            }

            int orient = ExactPredicates.Orient2d(
                new Vector2d(pa.x, pa.y),
                new Vector2d(pb.x, pb.y),
                new Vector2d(pc.x, pc.y));
            if (orient <= 0) {
                error = string.Empty;
                return true;
            }

            int tid = mesh.AppendTriangle(a, b, c, groupId);
            if (tid < 0) {
                error = $"DMesh3.AppendTriangle rejected triangle ({a}, {b}, {c}) with code {tid}.";
                return false;
            }
            added = true;
            error = string.Empty;
            return true;
        }
    }
}
