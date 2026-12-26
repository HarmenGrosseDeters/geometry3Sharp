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

        /// <summary> Multiplier mapping boundary arc length (skirt) and XY coordinates (core) to UVs (<c>&gt;= 0</c>). </summary>
        public double UvScale = 1.0;

        /// <summary> If true (default), includes the opaque triangulated core in triangle group <c>0</c>. </summary>
        public bool BuildOpaqueCore = true;

        /// <summary> Whether to emit feathered skirts around holes of <see cref="GeneralPolygon"/> (core always respects holes). </summary>
        public bool IncludeHoles = true;

        /// <summary> Optional maximum edge length for core refinement via <see cref="QualityMesh2"/> (<c>0</c> uses exact CDT without refinement). </summary>
        public double CoreMaxEdgeLength = 0.0;

        /// <summary> Optional cancellation token checked during core meshing and skirt emission. </summary>
        public CancellationToken Cancellation = default;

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

            if (Cancellation.IsCancellationRequested)
                return Cancelled();

            if ((Polygon == null && GeneralPolygon == null) ||
                (Polygon != null && GeneralPolygon != null)) {
                return Fail("Set either Polygon or GeneralPolygon (exclusively).");
            }
            if (!(FeatherWidth > 0.0) || double.IsInfinity(FeatherWidth))
                return Fail("FeatherWidth must be finite and positive.");
            if (!(MiterLimit >= 1.0) || double.IsInfinity(MiterLimit))
                return Fail("MiterLimit must be finite and at least 1.0.");
            if (!(UvScale >= 0.0) || double.IsInfinity(UvScale))
                return Fail("UvScale must be finite and non-negative.");
            if (!(CoreMaxEdgeLength >= 0.0) || double.IsInfinity(CoreMaxEdgeLength))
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
                var vMap = new int[cm.Vertices.Count];
                for (int i = 0; i < vMap.Length; ++i)
                    vMap[i] = -1;

                for (int t = 0; t < cm.TriangleCount; ++t) {
                    if (Cancellation.IsCancellationRequested)
                        return Cancelled();

                    Index3i tri = cm.Triangles[t];
                    int va = GetOrAddCoreVertex(mesh, cm.Vertices, vMap, tri.a, UvScale);
                    int vb = GetOrAddCoreVertex(mesh, cm.Vertices, vMap, tri.b, UvScale);
                    int vc = GetOrAddCoreVertex(mesh, cm.Vertices, vMap, tri.c, UvScale);
                    if (PolygonEdgeRibbon2d.AppendCheckedTriangle(mesh, va, vb, vc, 0))
                        coreTris++;
                }
            }

            int skirtRingCount = IncludeHoles ? allRings.Count : 1;
            double innerW = Outward ? 0.0 : FeatherWidth;
            double outerW = Outward ? FeatherWidth : 0.0;
            Vector3f colorInner = Outward ? Vector3f.One : Vector3f.Zero;
            Vector3f colorOuter = Outward ? Vector3f.Zero : Vector3f.One;
            float innerV = Outward ? 0.0f : 1.0f;
            float outerV = Outward ? 1.0f : 0.0f;

            for (int r = 0; r < skirtRingCount; ++r) {
                if (Cancellation.IsCancellationRequested)
                    return Cancelled();

                List<Vector2d> pts = allRings[r];
                int n = pts.Count;
                var tangents = new Vector2d[n];
                var normals = new Vector2d[n];
                var lengths = new double[n];
                var allEdges = new int[n];

                for (int e = 0; e < n; ++e) {
                    Vector2d diff = pts[(e + 1) % n] - pts[e];
                    double len = PolygonEdgeRibbon2d.SafeLength(diff);
                    if (!(len > 0.0) || double.IsInfinity(len))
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
                    innerV, outerV, Cancellation, out int added, out bool cancelled);
                if (cancelled)
                    return Cancelled();
                skirtTris += added;
            }

            Result = mesh;
            CoreTriangleCount = coreTris;
            SkirtTriangleCount = skirtTris;
            Status = RibbonStatus.Success;
            return true;
        }

        static int GetOrAddCoreVertex(
            DMesh3 mesh,
            IReadOnlyList<Vector2d> verts,
            int[] map,
            int idx,
            double uvScale)
        {
            int mapped = map[idx];
            if (mapped >= 0)
                return mapped;
            Vector2d p = verts[idx];
            var info = new NewVertexInfo {
                v = new Vector3d(p.x, p.y, 0.0),
                n = Vector3f.AxisZ,
                c = Vector3f.One,
                uv = new Vector2f((float)(p.x * uvScale), (float)(p.y * uvScale)),
                bHaveN = true,
                bHaveC = true,
                bHaveUV = true
            };
            mapped = mesh.AppendVertex(info);
            map[idx] = mapped;
            return mapped;
        }

        static bool NormalizeRingWinding(List<Vector2d> pts, bool expectCCW, out string error)
        {
            double area2 = 0.0;
            Vector2d o = pts[0];
            for (int i = 1; i + 1 < pts.Count; ++i) {
                Vector2d v1 = pts[i] - o;
                Vector2d v2 = pts[i + 1] - o;
                area2 += v1.x * v2.y - v1.y * v2.x;
            }
            if (area2 == 0.0) {
                error = "Ring has zero signed area.";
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
            return false;
        }

        bool Cancelled()
        {
            Status = RibbonStatus.Cancelled;
            Error = "Operation cancelled.";
            Result = null;
            CoreTriangleCount = 0;
            SkirtTriangleCount = 0;
            return false;
        }
    }
}
