// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#nullable enable

using System;
using System.Collections.Generic;
using System.Threading;
using g3;

namespace gs
{
    /// <summary>
    /// Generates an alpha-feathered edge skirt strip (<c>VertexColors</c> ramping <c>1 -&gt; 0</c>) around a 2D
    /// <see cref="Polygon2d"/> or <see cref="GeneralPolygon2d"/>, optionally combined with an opaque interior core
    /// triangulated via <see cref="ConstrainedDelaunayMesh2"/> or <see cref="QualityMesh2"/>.
    /// <para>
    /// Output triangles lie in the XY plane (<c>z = 0</c>) with counter-clockwise <c>+Z</c> orientation:
    /// triangle group <c>0</c> is the opaque interior core (<c>VertexColors = (1, 1, 1)</c>), and
    /// triangle group <c>1</c> is the feathered skirt (<c>(1, 1, 1)</c> on the polygon boundary at <c>v = 0</c>,
    /// fading to <c>(0, 0, 0)</c> at the feathered outer/inner edge at <c>v = 1</c>).
    /// </para>
    /// <para>
    /// When <see cref="BuildOpaqueCore"/> is enabled, coordinates must stay within <see cref="DelaunayMesh2.CoordinateLimit"/>
    /// (<c>1e70</c>), and all output <c>float</c> UVs (<c>(x * UvScale, y * UvScale)</c> on core vertices and
    /// <c>(arcLength * UvScale, v)</c> on skirt vertices) must fit within finite single-precision <c>float</c> range
    /// (for large UTM coordinates, recenter locally or choose <see cref="UvScale"/> accordingly). When
    /// <see cref="CoreMaxEdgeLength"/> is positive, the feathered skirt is traced along the refined core boundary loops
    /// so core and skirt match edge-for-edge with zero T-junctions.
    /// </para>
    /// </summary>
    public sealed class FeatheredSkirt2d
    {
        /// <summary> Single polygon boundary (mutually exclusive with <see cref="GeneralPolygon"/>). </summary>
        public Polygon2d? Polygon;

        /// <summary> Polygon with outer boundary and optional holes (mutually exclusive with <see cref="Polygon"/>). </summary>
        public GeneralPolygon2d? GeneralPolygon;

        /// <summary> Width of the feathered skirt strip (must be finite and &gt; 0). </summary>
        public double FeatherWidth = 0.2;

        /// <summary> If true (default), feathers outward from the polygon; if false, feathers inward from the boundary. </summary>
        public bool Outward = true;

        /// <summary> Maximum miter extension factor (<c>&gt;= 1.0</c>); sharper corners are beveled cleanly. </summary>
        public double MiterLimit = 2.0;

        /// <summary> Multiplier mapping boundary arc length (skirt) and XY coordinates (core) to single-precision <c>float</c> UVs (<c>&gt;= 0</c>). </summary>
        public double UvScale = 1.0;

        /// <summary> If true (default), includes the opaque triangulated core in triangle group <c>0</c>. </summary>
        public bool BuildOpaqueCore = true;

        /// <summary> Whether to emit feathered skirts around holes of <see cref="GeneralPolygon"/> (core always respects holes). </summary>
        public bool IncludeHoles = true;

        /// <summary> Optional maximum edge length for core refinement via <see cref="QualityMesh2"/> (<c>0</c> uses exact CDT without refinement). </summary>
        public double CoreMaxEdgeLength = 0.0;

        /// <summary> Optional cancellation token checked during core meshing and skirt emission. </summary>
        public CancellationToken Cancellation = default;

        internal Action? OnStepForTests;

        /// <summary> Outcome status of the most recent <see cref="Compute"/> call. </summary>
        public RibbonStatus Status { get; private set; } = RibbonStatus.NotComputed;

        /// <summary> Diagnostic message when <see cref="Status"/> is not <see cref="RibbonStatus.Success"/>. </summary>
        public string Error { get; private set; } = string.Empty;

        /// <summary> Generated mesh in the XY plane (<c>z = 0</c>) with normals, UVs, colors, and triangle groups. </summary>
        public DMesh3? Result { get; private set; }

        /// <summary> Number of opaque core triangles emitted in triangle group <c>0</c>. </summary>
        public int CoreTriangleCount { get; private set; }

        /// <summary> Number of feathered skirt triangles emitted in triangle group <c>1</c>. </summary>
        public int SkirtTriangleCount { get; private set; }

        /// <summary> True if <see cref="QualityMesh2"/> hit its Steiner-point budget during core refinement. </summary>
        public bool SteinerLimitReached { get; private set; }

        /// <summary> Number of residual triangles in <see cref="ConstrainedMesh2.BadTriangles"/> reported by core meshing. </summary>
        public int BadTriangleCount { get; private set; }

        /// <summary>
        /// Convenience factory building an opaque core (group <c>0</c>) and outward feathered skirt (group <c>1</c>)
        /// for <paramref name="polygon"/>.
        /// </summary>
        public static FeatheredSkirt2d BuildOpaqueCoreAndSkirt(
            Polygon2d polygon,
            double featherWidth = 0.2,
            double coreMaxEdgeLength = 0.0,
            double miterLimit = 2.0,
            double uvScale = 1.0,
            CancellationToken cancellation = default)
        {
            var op = new FeatheredSkirt2d {
                Polygon = polygon,
                FeatherWidth = featherWidth,
                Outward = true,
                MiterLimit = miterLimit,
                UvScale = uvScale,
                BuildOpaqueCore = true,
                CoreMaxEdgeLength = coreMaxEdgeLength,
                Cancellation = cancellation
            };
            op.Compute();
            return op;
        }

        /// <summary>
        /// Convenience factory building an opaque core (group <c>0</c>) and outward feathered skirt (group <c>1</c>)
        /// for <paramref name="generalPolygon"/>.
        /// </summary>
        public static FeatheredSkirt2d BuildOpaqueCoreAndSkirt(
            GeneralPolygon2d generalPolygon,
            double featherWidth = 0.2,
            double coreMaxEdgeLength = 0.0,
            double miterLimit = 2.0,
            double uvScale = 1.0,
            bool includeHoles = true,
            CancellationToken cancellation = default)
        {
            var op = new FeatheredSkirt2d {
                GeneralPolygon = generalPolygon,
                FeatherWidth = featherWidth,
                Outward = true,
                MiterLimit = miterLimit,
                UvScale = uvScale,
                BuildOpaqueCore = true,
                IncludeHoles = includeHoles,
                CoreMaxEdgeLength = coreMaxEdgeLength,
                Cancellation = cancellation
            };
            op.Compute();
            return op;
        }

        /// <summary>
        /// Builds the feathered skirt (and optional opaque core). Reusable across multiple calls on the same instance.
        /// </summary>
        /// <returns>True if <see cref="Status"/> is <see cref="RibbonStatus.Success"/>; false otherwise.</returns>
        public bool Compute()
        {
            Status = RibbonStatus.NotComputed;
            Error = string.Empty;
            Result = null;
            CoreTriangleCount = 0;
            SkirtTriangleCount = 0;
            SteinerLimitReached = false;
            BadTriangleCount = 0;

            if (Cancellation.IsCancellationRequested)
                return Cancelled();

            if ((Polygon == null && GeneralPolygon == null) ||
                (Polygon != null && GeneralPolygon != null)) {
                return Fail("Set either Polygon or GeneralPolygon (exclusively).");
            }
            if (!(FeatherWidth > 0.0) || !MathUtil.IsFinite(FeatherWidth))
                return Fail("FeatherWidth must be finite and positive.");
            if (!(MiterLimit >= 1.0) || !MathUtil.IsFinite(MiterLimit))
                return Fail("MiterLimit must be finite and at least 1.0.");
            if (!(UvScale >= 0.0) || !MathUtil.IsFinite(UvScale))
                return Fail("UvScale must be finite and non-negative.");
            if (!(CoreMaxEdgeLength >= 0.0) || !MathUtil.IsFinite(CoreMaxEdgeLength))
                return Fail("CoreMaxEdgeLength must be finite and non-negative.");

            var allRings = new List<List<Vector2d>>();
            if (Polygon != null) {
                if (!PolygonEdgeRibbon2d.CleanRing(Polygon, out List<Vector2d>? cleaned, out string err))
                    return Fail(err);
                if (!NormalizeRingWinding(cleaned!, expectCCW: true, out string windErr))
                    return Fail(windErr);
                allRings.Add(cleaned!);
            } else {
                GeneralPolygon2d gp = GeneralPolygon!;
                if (gp.Outer == null)
                    return Fail("GeneralPolygon.Outer must not be null.");
                if (!PolygonEdgeRibbon2d.CleanRing(gp.Outer, out List<Vector2d>? outerClean, out string outerErr))
                    return Fail("Outer ring: " + outerErr);
                if (!NormalizeRingWinding(outerClean!, expectCCW: true, out string outerWindErr))
                    return Fail("Outer ring: " + outerWindErr);
                allRings.Add(outerClean!);

                for (int h = 0; h < gp.Holes.Count; ++h) {
                    Polygon2d hole = gp.Holes[h];
                    if (hole == null)
                        return Fail($"Hole {h} is null.");
                    if (!PolygonEdgeRibbon2d.CleanRing(hole, out List<Vector2d>? holeClean, out string holeErr))
                        return Fail($"Hole {h}: " + holeErr);
                    if (!NormalizeRingWinding(holeClean!, expectCCW: false, out string holeWindErr))
                        return Fail($"Hole {h}: " + holeWindErr);
                    allRings.Add(holeClean!);
                }
            }

            var mesh = new DMesh3(bWantNormals: true, bWantColors: true, bWantUVs: true, bWantTriGroups: true);
            int coreTris = 0;
            int skirtTris = 0;
            bool steinerReached = false;
            int badCount = 0;
            List<List<Vector2d>> skirtRings;

            if (BuildOpaqueCore) {
                var input = new ConstrainedMesh2Input();
                for (int r = 0; r < allRings.Count; ++r) {
                    List<Vector2d> ring = allRings[r];
                    var indices = new int[ring.Count];
                    for (int i = 0; i < ring.Count; ++i) {
                        indices[i] = input.Points.Count;
                        input.Points.Add(ring[i]);
                    }
                    input.Rings.Add(new Mesh2Ring(indices, hole: r > 0));
                }

                ConstrainedTriangulation2Result triRes;
                try {
                    if (CoreMaxEdgeLength > 0.0) {
                        double maxLen = CoreMaxEdgeLength;
                        var qm = new QualityMesh2 {
                            MinAngle = 20.0,
                            SizeFunction = (x, y) => maxLen
                        };
                        triRes = qm.Compute(input, Cancellation);
                    } else {
                        triRes = new ConstrainedDelaunayMesh2().Compute(input, Cancellation);
                    }
                } catch (OperationCanceledException) {
                    return Cancelled();
                } catch (ArgumentException ex) {
                    return Fail("Core triangulation failed: " + ex.Message);
                }

                if (Cancellation.IsCancellationRequested)
                    return Cancelled();
                if (triRes.Status != Triangulation2Status.Success || triRes.Mesh == null)
                    return Fail(triRes.FailureDetail ?? $"Core triangulation failed ({triRes.Status}: {triRes.FailureKind}).");

                ConstrainedMesh2 cm = triRes.Mesh;
                steinerReached = cm.SteinerLimitReached;
                badCount = cm.BadTriangles.Count;

                var vMap = new int[cm.Vertices.Count];
                for (int i = 0; i < vMap.Length; ++i)
                    vMap[i] = -1;

                for (int t = 0; t < cm.TriangleCount; ++t) {
                    OnStepForTests?.Invoke();
                    if (Cancellation.IsCancellationRequested)
                        return Cancelled();

                    Index3i tri = cm.Triangles[t];
                    if (!TryGetOrAddCoreVertex(mesh, cm.Vertices, vMap, tri.a, UvScale, out int va, out string vErr) ||
                        !TryGetOrAddCoreVertex(mesh, cm.Vertices, vMap, tri.b, UvScale, out int vb, out vErr) ||
                        !TryGetOrAddCoreVertex(mesh, cm.Vertices, vMap, tri.c, UvScale, out int vc, out vErr))
                        return Fail(vErr);

                    if (!PolygonEdgeRibbon2d.TryAppendCheckedTriangle(mesh, va, vb, vc, 0, out bool added, out string triErr))
                        return Fail(triErr);
                    if (!added)
                        return Fail($"Core triangle {t} is degenerate or not counter-clockwise.");
                    coreTris++;
                }

                if (coreTris == 0)
                    return Fail("Core triangulation produced zero valid triangles.");

                // Trace the refined boundary loops directly from the constrained mesh so skirt and core match edge-for-edge (zero T-junctions).
                if (!ExtractBoundaryLoops(cm, IncludeHoles, out skirtRings, out string loopErr))
                    return Fail(loopErr);
            } else {
                skirtRings = new List<List<Vector2d>>(IncludeHoles ? allRings.Count : 1);
                int count = IncludeHoles ? allRings.Count : 1;
                for (int r = 0; r < count; ++r)
                    skirtRings.Add(allRings[r]);
            }

            double innerW = Outward ? 0.0 : FeatherWidth;
            double outerW = Outward ? FeatherWidth : 0.0;
            Vector3f colorInner = Outward ? Vector3f.One : Vector3f.Zero;
            Vector3f colorOuter = Outward ? Vector3f.Zero : Vector3f.One;
            float innerV = Outward ? 0.0f : 1.0f;
            float outerV = Outward ? 1.0f : 0.0f;

            for (int r = 0; r < skirtRings.Count; ++r) {
                if (Cancellation.IsCancellationRequested)
                    return Cancelled();

                List<Vector2d> pts = skirtRings[r];
                int n = pts.Count;
                var tangents = new Vector2d[n];
                var normals = new Vector2d[n];
                var lengths = new double[n];
                var allEdges = new int[n];

                for (int e = 0; e < n; ++e) {
                    Vector2d diff = pts[(e + 1) % n] - pts[e];
                    double len = CatmullRomCurve2.SafeLength(diff);
                    if (!(len > 0.0) || !MathUtil.IsFinite(len))
                        return Fail($"Ring {r} edge {e} has zero length or overflows double range.");
                    Vector2d t = new Vector2d(diff.x / len, diff.y / len);
                    tangents[e] = t;
                    normals[e] = new Vector2d(t.y, -t.x);
                    lengths[e] = len;
                    allEdges[e] = e;
                }

                PolygonEdgeRibbon2d.EmitRun(
                    mesh, pts, tangents, normals, lengths, allEdges, isClosed: true,
                    innerW, outerW, MiterLimit, UvScale,
                    groupId: 1, colorInner, colorOuter,
                    innerV, outerV, Cancellation, OnStepForTests,
                    out int added, out bool cancelled, out string runErr);
                if (cancelled)
                    return Cancelled();
                if (runErr.Length > 0)
                    return Fail(runErr);
                skirtTris += added;
            }

            if (skirtTris == 0)
                return Fail("Skirt generation produced zero valid triangles.");

            Result = mesh;
            CoreTriangleCount = coreTris;
            SkirtTriangleCount = skirtTris;
            SteinerLimitReached = steinerReached;
            BadTriangleCount = badCount;
            Status = RibbonStatus.Success;
            return true;
        }

        static bool ExtractBoundaryLoops(
            ConstrainedMesh2 cm,
            bool includeHoles,
            out List<List<Vector2d>> loops,
            out string error)
        {
            loops = new List<List<Vector2d>>();
            int nv = cm.Vertices.Count;
            var firstOut = new int[nv];
            for (int i = 0; i < nv; ++i)
                firstOut[i] = -1;

            var edgeFrom = new List<int>();
            var edgeTo = new List<int>();
            var nextOut = new List<int>();

            for (int t = 0; t < cm.TriangleCount; ++t) {
                Index3i tri = cm.Triangles[t];
                Index3i nbr = cm.Neighbours[t];
                for (int k = 0; k < 3; ++k) {
                    if (nbr[k] >= 0)
                        continue;
                    int u = tri[(k + 1) % 3];
                    int v = tri[(k + 2) % 3];
                    int eIdx = edgeFrom.Count;
                    edgeFrom.Add(u);
                    edgeTo.Add(v);
                    nextOut.Add(firstOut[u]);
                    firstOut[u] = eIdx;
                }
            }

            int edgeCount = edgeFrom.Count;
            if (edgeCount == 0) {
                error = "Core mesh has no boundary edges.";
                return false;
            }

            var used = new bool[edgeCount];
            for (int startEdge = 0; startEdge < edgeCount; ++startEdge) {
                if (used[startEdge])
                    continue;

                var loopPts = new List<Vector2d>();
                int currEdge = startEdge;
                int startVert = edgeFrom[startEdge];
                int safety = 0;

                while (true) {
                    used[currEdge] = true;
                    int u = edgeFrom[currEdge];
                    int v = edgeTo[currEdge];
                    loopPts.Add(cm.Vertices[u]);

                    if (v == startVert)
                        break;
                    if (++safety > edgeCount) {
                        error = "Boundary loop extraction failed to close.";
                        return false;
                    }

                    int chosen = -1;
                    int cand = firstOut[v];
                    int candCount = 0;
                    while (cand >= 0) {
                        if (!used[cand]) {
                            if (chosen < 0)
                                chosen = cand;
                            candCount++;
                        }
                        cand = nextOut[cand];
                    }

                    if (chosen < 0) {
                        error = "Open boundary edge encountered during loop extraction.";
                        return false;
                    }

                    if (candCount > 1) {
                        // Pinch vertex: pick outgoing edge making the sharpest right-hand turn to keep interior on the left.
                        Vector2d pv = cm.Vertices[v];
                        Vector2d dirIn = pv - cm.Vertices[u];
                        double lenIn = CatmullRomCurve2.SafeLength(dirIn);
                        Vector2d tin = lenIn > 0.0 ? new Vector2d(dirIn.x / lenIn, dirIn.y / lenIn) : Vector2d.AxisX;

                        double bestScore = double.NegativeInfinity;
                        cand = firstOut[v];
                        while (cand >= 0) {
                            if (!used[cand]) {
                                Vector2d dirOut = cm.Vertices[edgeTo[cand]] - pv;
                                double lenOut = CatmullRomCurve2.SafeLength(dirOut);
                                Vector2d tout = lenOut > 0.0 ? new Vector2d(dirOut.x / lenOut, dirOut.y / lenOut) : Vector2d.AxisX;
                                // CCW angle from -tin to tout in [0, 2*pi): rank by (-cross, dot) via half-plane key.
                                double dot = -(tin.x * tout.x + tin.y * tout.y);
                                double cross = -(tin.x * tout.y - tin.y * tout.x);
                                double key = cross >= 0.0 ? (1.0 - dot) : (3.0 + dot);
                                if (key > bestScore) {
                                    bestScore = key;
                                    chosen = cand;
                                }
                            }
                            cand = nextOut[cand];
                        }
                    }

                    currEdge = chosen;
                }

                if (loopPts.Count < 3) {
                    error = "Extracted boundary loop has fewer than 3 vertices.";
                    return false;
                }

                if (!ComputeScaledSignedArea2(loopPts, out double area2)) {
                    error = "Extracted boundary loop has zero or non-finite signed area.";
                    return false;
                }

                if (includeHoles || area2 > 0.0)
                    loops.Add(loopPts);
            }

            if (loops.Count == 0) {
                error = "No outer boundary loop found in core triangulation.";
                return false;
            }
            error = string.Empty;
            return true;
        }

        static bool TryGetOrAddCoreVertex(
            DMesh3 mesh,
            IReadOnlyList<Vector2d> verts,
            int[] map,
            int idx,
            double uvScale,
            out int vertexId,
            out string error)
        {
            int mapped = map[idx];
            if (mapped >= 0) {
                vertexId = mapped;
                error = string.Empty;
                return true;
            }
            Vector2d p = verts[idx];
            if (!p.IsFinite) {
                vertexId = -1;
                error = "Core vertex position is not finite.";
                return false;
            }
            double ux = p.x * uvScale;
            double uy = p.y * uvScale;
            float fu = (float)ux;
            float fv = (float)uy;
            if (!MathUtil.IsFinite(ux) || !MathUtil.IsFinite(uy) || !MathUtil.IsFinite(fu) || !MathUtil.IsFinite(fv)) {
                vertexId = -1;
                error = "Core UV coordinates overflow single-precision float range.";
                return false;
            }
            var info = new NewVertexInfo {
                v = new Vector3d(p.x, p.y, 0.0),
                n = Vector3f.AxisZ,
                c = Vector3f.One,
                uv = new Vector2f(fu, fv),
                bHaveN = true,
                bHaveC = true,
                bHaveUV = true
            };
            mapped = mesh.AppendVertex(info);
            map[idx] = mapped;
            vertexId = mapped;
            error = string.Empty;
            return true;
        }

        static bool ComputeScaledSignedArea2(List<Vector2d> pts, out double area2)
        {
            area2 = 0.0;
            double maxCoord = 0.0;
            for (int i = 0; i < pts.Count; ++i)
                maxCoord = Math.Max(maxCoord, Math.Max(Math.Abs(pts[i].x), Math.Abs(pts[i].y)));
            if (!(maxCoord > 0.0) || !MathUtil.IsFinite(maxCoord))
                return false;

            int exp = (int)(((BitConverter.DoubleToInt64Bits(maxCoord) >> 52) & 0x7FFL) - 1023L);
            int shift = -exp;
            double ox = ExactPoint3.ScaleB(pts[0].x, shift);
            double oy = ExactPoint3.ScaleB(pts[0].y, shift);

            double sum = 0.0;
            for (int i = 1; i + 1 < pts.Count; ++i) {
                double x1 = ExactPoint3.ScaleB(pts[i].x, shift) - ox;
                double y1 = ExactPoint3.ScaleB(pts[i].y, shift) - oy;
                double x2 = ExactPoint3.ScaleB(pts[i + 1].x, shift) - ox;
                double y2 = ExactPoint3.ScaleB(pts[i + 1].y, shift) - oy;
                sum += x1 * y2 - y1 * x2;
            }
            if (!MathUtil.IsFinite(sum) || sum == 0.0)
                return false;
            area2 = sum;
            return true;
        }

        static bool NormalizeRingWinding(List<Vector2d> pts, bool expectCCW, out string error)
        {
            if (!ComputeScaledSignedArea2(pts, out double area2)) {
                error = "Ring has zero or non-finite signed area.";
                return false;
            }
            if ((expectCCW && area2 < 0.0) || (!expectCCW && area2 > 0.0))
                pts.Reverse();
            error = string.Empty;
            return true;
        }

        bool Fail(string message)
        {
            Status = RibbonStatus.InvalidInput;
            Error = message;
            Result = null;
            CoreTriangleCount = 0;
            SkirtTriangleCount = 0;
            SteinerLimitReached = false;
            BadTriangleCount = 0;
            return false;
        }

        bool Cancelled()
        {
            Status = RibbonStatus.Cancelled;
            Error = "Operation cancelled.";
            Result = null;
            CoreTriangleCount = 0;
            SkirtTriangleCount = 0;
            SteinerLimitReached = false;
            BadTriangleCount = 0;
            return false;
        }
    }
}
