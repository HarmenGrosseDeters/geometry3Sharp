// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#nullable enable
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Threading;
using g3;

namespace gs
{
    /// <summary> Outcome status of <see cref="PolygonGradient2d"/>. </summary>
    public enum PolygonGradientStatus
    {
        /// <summary> <see cref="PolygonGradient2d.Compute"/> has not been called yet. </summary>
        NotComputed = 0,
        /// <summary> Gradient mesh, boundary distances, normalized depths, and inward normals were computed. </summary>
        Success = 1,
        /// <summary> Input polygon or parameter is null, non-finite, out of coordinate range, or degenerate. </summary>
        InvalidInput = 2,
        /// <summary> Underlying constrained or quality 2D triangulation failed. </summary>
        TriangulationFailed = 3,
        /// <summary> Computation was cancelled via <see cref="PolygonGradient2d.Cancellation"/>. </summary>
        Cancelled = 4
    }

    /// <summary>
    /// Computes exact boundary distance, <see cref="StraightSkeleton2d"/>-normalized interior depth (<c>0..1</c>),
    /// and unit inward boundary normals on every vertex of a triangulated <see cref="GeneralPolygon2d"/> (or simple
    /// <see cref="Polygon2d"/>), and emits a shader-ready XY <see cref="DMesh3"/> via <see cref="ToShadedMesh2d"/>.
    /// <para>
    /// Guarantees: deterministic and <c>2^k</c> scale-invariant (<see cref="NormalizedDepths"/> and
    /// <see cref="InwardNormals"/> are bit-identical under power-of-two scaling when <see cref="TargetEdgeLength"/>
    /// is scaled identically). Caller input polygons are never mutated. Instances may be reused across calls to
    /// <see cref="Compute"/>; instances are not thread safe.
    /// </para>
    /// </summary>
    public sealed class PolygonGradient2d
    {
        /// <summary> Input polygon with optional holes (takes precedence over <see cref="Polygon"/> when both are set). </summary>
        public GeneralPolygon2d? GeneralPolygon { get; set; }

        /// <summary> Input simple polygon (used when <see cref="GeneralPolygon"/> is null). </summary>
        public Polygon2d? Polygon { get; set; }

        /// <summary>
        /// Target maximum edge length for interior refinement. When <c>&gt; 0</c>, <see cref="QualityMesh2"/> refines
        /// the interior so gradients vary smoothly; when <c>0</c>, <see cref="ConstrainedDelaunayMesh2"/> is used
        /// without interior refinement.
        /// </summary>
        public double TargetEdgeLength { get; set; } = 0.0;

        /// <summary>
        /// When <c>true</c> (default), computes <see cref="MaxDepth"/> from <see cref="StraightSkeleton2d"/> max node
        /// time (falling back to the maximum vertex boundary distance if the skeleton does not succeed or returns zero).
        /// </summary>
        public bool UseStraightSkeletonMaxDepth { get; set; } = true;

        /// <summary> Optional cancellation token checked during computation and meshing. </summary>
        public CancellationToken Cancellation { get; set; } = default;

        /// <summary> Status of the most recent <see cref="Compute"/> call. </summary>
        public PolygonGradientStatus Status { get; private set; } = PolygonGradientStatus.NotComputed;

        /// <summary> Error or refusal message when <see cref="Status"/> is not <see cref="PolygonGradientStatus.Success"/>. </summary>
        public string Error { get; private set; } = "";

        /// <summary> Triangulated 2D domain mesh on success; null otherwise. </summary>
        public ConstrainedMesh2? Mesh { get; private set; }

        /// <summary> Exact Euclidean distance from each mesh vertex to the nearest boundary segment (0 on boundary vertices). </summary>
        public double[]? BoundaryDistances { get; private set; }

        /// <summary> Interior depth normalized by <see cref="MaxDepth"/> and clamped to <c>[0, 1]</c>. </summary>
        public double[]? NormalizedDepths { get; private set; }

        /// <summary>
        /// Unit inward direction per vertex: away from the nearest boundary point for interior vertices, and the unit
        /// inward angle bisector of incident domain boundary edges for boundary vertices (consistent for outer rings and holes).
        /// </summary>
        public Vector2d[]? InwardNormals { get; private set; }

        /// <summary> Normalization depth used to compute <see cref="NormalizedDepths"/>. </summary>
        public double MaxDepth { get; private set; }

        /// <summary>
        /// Computes (or recomputes) the triangulation, boundary distances, normalized depths, and inward normals.
        /// Resets all output properties on every call so an instance can be reused safely.
        /// </summary>
        /// <returns> <c>true</c> iff <see cref="Status"/> is <see cref="PolygonGradientStatus.Success"/>. </returns>
        public bool Compute()
        {
            ResetOutputs();

            if (Cancellation.IsCancellationRequested) {
                return Fail(PolygonGradientStatus.Cancelled, "Computation was cancelled.");
            }

            if (double.IsNaN(TargetEdgeLength) || double.IsInfinity(TargetEdgeLength) || TargetEdgeLength < 0.0) {
                return Fail(PolygonGradientStatus.InvalidInput, "TargetEdgeLength must be finite and non-negative.");
            }

            GeneralPolygon2d? sourcePoly = GeneralPolygon;
            if (sourcePoly == null) {
                if (Polygon == null)
                    return Fail(PolygonGradientStatus.InvalidInput, "Either GeneralPolygon or Polygon must be provided.");
                sourcePoly = new GeneralPolygon2d(Polygon);
            }

            if (sourcePoly.Outer == null)
                return Fail(PolygonGradientStatus.InvalidInput, "Outer polygon ring is null.");

            if (!TryNormalizeRing(sourcePoly.Outer, wantCcw: true, out Vector2d[]? outerRing, out string ringErr))
                return Fail(PolygonGradientStatus.InvalidInput, "Outer ring: " + ringErr);

            var holeRings = new List<Vector2d[]>(sourcePoly.Holes.Count);
            for (int hi = 0; hi < sourcePoly.Holes.Count; ++hi) {
                if (Cancellation.IsCancellationRequested)
                    return Fail(PolygonGradientStatus.Cancelled, "Computation was cancelled.");
                Polygon2d? hole = sourcePoly.Holes[hi];
                if (hole == null)
                    return Fail(PolygonGradientStatus.InvalidInput, $"Hole {hi} is null.");
                if (!TryNormalizeRing(hole, wantCcw: false, out Vector2d[]? holeRing, out string holeErr))
                    return Fail(PolygonGradientStatus.InvalidInput, $"Hole {hi}: " + holeErr);
                holeRings.Add(holeRing!);
            }

            // Build an immutable copy for StraightSkeleton2d so caller inputs are never mutated
            var normalizedCopy = new GeneralPolygon2d(new Polygon2d(outerRing!));
            for (int hi = 0; hi < holeRings.Count; ++hi)
                normalizedCopy.AddHole(new Polygon2d(holeRings[hi]), bCheckContainment: false, bCheckOrientation: false);

            // Build ConstrainedMesh2Input
            var meshInput = new ConstrainedMesh2Input();
            AddRingToInput(meshInput, outerRing!, isHole: false);
            for (int hi = 0; hi < holeRings.Count; ++hi)
                AddRingToInput(meshInput, holeRings[hi], isHole: true);

            ConstrainedTriangulation2Result triRes;
            try {
                if (TargetEdgeLength > 0.0) {
                    double target = TargetEdgeLength;
                    var qm = new QualityMesh2 {
                        MinAngle = 20.0,
                        ResolveCrossings = false,
                        SizeFunction = (_, _) => target
                    };
                    triRes = qm.Compute(meshInput, Cancellation);
                } else {
                    var cdt = new ConstrainedDelaunayMesh2 {
                        ResolveCrossings = false
                    };
                    triRes = cdt.Compute(meshInput, Cancellation);
                }
            } catch (OperationCanceledException) {
                return Fail(PolygonGradientStatus.Cancelled, "Triangulation was cancelled.");
            } catch (ArgumentException ex) {
                return Fail(PolygonGradientStatus.InvalidInput, ex.Message);
            }

            if (Cancellation.IsCancellationRequested)
                return Fail(PolygonGradientStatus.Cancelled, "Computation was cancelled.");

            if (triRes.Status != Triangulation2Status.Success || triRes.Mesh == null || triRes.Mesh.TriangleCount == 0) {
                string reason = !string.IsNullOrEmpty(triRes.FailureDetail) ? triRes.FailureDetail : triRes.Status.ToString();
                return Fail(PolygonGradientStatus.TriangulationFailed, reason);
            }

            ConstrainedMesh2 mesh = triRes.Mesh;
            int vCount = mesh.Vertices.Count;
            int tCount = mesh.TriangleCount;

            // Collect exact boundary segments from the normalized outer + hole rings
            var segStarts = new List<Vector2d>(outerRing!.Length + holeRings.Count * 8);
            var segEnds = new List<Vector2d>(outerRing.Length + holeRings.Count * 8);
            AppendRingSegments(outerRing, segStarts, segEnds);
            for (int hi = 0; hi < holeRings.Count; ++hi)
                AppendRingSegments(holeRings[hi], segStarts, segEnds);

            int normExp = ComputePow2Exp(mesh.Vertices, segStarts, segEnds);

            // Build normalized segment quadtree when segment count is large enough to benefit
            int segCount = segStarts.Count;
            var normSegA = new Vector2d[segCount];
            var normSegB = new Vector2d[segCount];
            SegmentQuadtree2d? segTree = null;
            for (int si = 0; si < segCount; ++si) {
                normSegA[si] = ScalePow2(segStarts[si], -normExp);
                normSegB[si] = ScalePow2(segEnds[si], -normExp);
            }
            if (segCount > 32) {
                var verts3 = new Vector3d[segCount * 2];
                var edges = new Index2i[segCount];
                for (int si = 0; si < segCount; ++si) {
                    Vector2d a = normSegA[si];
                    Vector2d b = normSegB[si];
                    verts3[si * 2] = new Vector3d(a.x, a.y, 0.0);
                    verts3[si * 2 + 1] = new Vector3d(b.x, b.y, 0.0);
                    edges[si] = new Index2i(si * 2, si * 2 + 1);
                }
                segTree = new SegmentQuadtree2d(verts3, edges, parallelBuild: false);
            }

            // Identify boundary vertices and accumulate exact unit inward edge normals from CCW domain boundary edges
            var isBoundary = new bool[vCount];
            var isUsed = new bool[vCount];
            var normalSum = new Vector2d[vCount];
            var fallbackEdgeNormal = new Vector2d[vCount];

            for (int ti = 0; ti < tCount; ++ti) {
                Index3i tr = mesh.Triangles[ti];
                Index3i nb = mesh.Neighbours[ti];
                isUsed[tr.a] = true;
                isUsed[tr.b] = true;
                isUsed[tr.c] = true;

                for (int k = 0; k < 3; ++k) {
                    if (nb[k] >= 0) continue;
                    int iu = tr[(k + 1) % 3];
                    int iv = tr[(k + 2) % 3];
                    isBoundary[iu] = true;
                    isBoundary[iv] = true;

                    Vector2d u = ScalePow2(mesh.Vertices[iu], -normExp);
                    Vector2d v = ScalePow2(mesh.Vertices[iv], -normExp);
                    Vector2d edgeIn = ComputeUnitInwardEdgeNormal(u, v);
                    if (edgeIn != Vector2d.Zero) {
                        normalSum[iu] += edgeIn;
                        normalSum[iv] += edgeIn;
                        fallbackEdgeNormal[iu] = edgeIn;
                        fallbackEdgeNormal[iv] = edgeIn;
                    }
                }
            }

            var distances = new double[vCount];
            var normals = new Vector2d[vCount];
            double maxVertexDist = 0.0;

            for (int vi = 0; vi < vCount; ++vi) {
                if ((vi & 255) == 0 && Cancellation.IsCancellationRequested)
                    return Fail(PolygonGradientStatus.Cancelled, "Computation was cancelled.");

                if (!isUsed[vi]) {
                    distances[vi] = 0.0;
                    normals[vi] = Vector2d.Zero;
                    continue;
                }

                if (isBoundary[vi]) {
                    distances[vi] = 0.0;
                    Vector2d bn = NormalizeScaled(normalSum[vi]);
                    normals[vi] = bn != Vector2d.Zero ? bn : fallbackEdgeNormal[vi];
                    continue;
                }

                Vector2d np = ScalePow2(mesh.Vertices[vi], -normExp);
                double bestNormDist;
                Vector2d nearestNormPt;

                if (segTree != null) {
                    int nearestId = segTree.FindNearest(np);
                    if (nearestId >= 0) {
                        nearestNormPt = ClosestPointOnSegment(np, normSegA[nearestId], normSegB[nearestId], out bestNormDist);
                    } else {
                        FindNearestBruteForce(np, normSegA, normSegB, out nearestNormPt, out bestNormDist);
                    }
                } else {
                    FindNearestBruteForce(np, normSegA, normSegB, out nearestNormPt, out bestNormDist);
                }

                double dist = bestNormDist > 0.0 ? ExactPoint3.ScaleB(bestNormDist, normExp) : 0.0;
                distances[vi] = dist;
                if (dist > maxVertexDist) maxVertexDist = dist;

                normals[vi] = NormalizeScaled(np - nearestNormPt);
            }

            double maxDepth = maxVertexDist;
            if (UseStraightSkeletonMaxDepth) {
                if (Cancellation.IsCancellationRequested)
                    return Fail(PolygonGradientStatus.Cancelled, "Computation was cancelled.");
                StraightSkeleton2dResult skel = StraightSkeleton2d.Compute(normalizedCopy);
                if (skel.Ok && skel.MaxSkeletonTime > 0.0 && MathUtil.IsFinite(skel.MaxSkeletonTime)) {
                    maxDepth = skel.MaxSkeletonTime;
                }
            }

            var depths = new double[vCount];
            if (maxDepth > 0.0) {
                for (int vi = 0; vi < vCount; ++vi) {
                    double d = distances[vi];
                    if (d <= 0.0) depths[vi] = 0.0;
                    else if (d >= maxDepth) depths[vi] = 1.0;
                    else depths[vi] = d / maxDepth;
                }
            }

            Mesh = mesh;
            BoundaryDistances = distances;
            NormalizedDepths = depths;
            InwardNormals = normals;
            MaxDepth = maxDepth;
            Status = PolygonGradientStatus.Success;
            Error = "";
            return true;
        }

        /// <summary>
        /// Builds an XY-plane <see cref="DMesh3"/> (<c>z = 0</c>, <c>+Z</c> CCW triangles) encoding
        /// <see cref="NormalizedDepths"/> and <see cref="InwardNormals"/> in vertex colors as
        /// <c>(depth, nx * 0.5 + 0.5, ny * 0.5 + 0.5)</c> and planar UVs <c>(x * uvScale, y * uvScale)</c>
        /// (stored as 32-bit floats; choose <paramref name="uvScale"/> so scaled coordinates fit in <c>float</c> range;
        /// overflowing values are stored as <c>0</c>).
        /// Returns <c>null</c> when <see cref="Status"/> is not <see cref="PolygonGradientStatus.Success"/>.
        /// </summary>
        /// <param name="uvScale"> Uniform UV scale multiplier (must be finite). </param>
        /// <exception cref="ArgumentException"> <paramref name="uvScale"/> is NaN or infinite. </exception>
        /// <exception cref="InvalidOperationException"> A mesh triangle could not be appended to the output <see cref="DMesh3"/>. </exception>
        public DMesh3? ToShadedMesh2d(double uvScale = 1.0)
        {
            if (!MathUtil.IsFinite(uvScale))
                throw new ArgumentException("uvScale must be finite.", nameof(uvScale));

            if (Status != PolygonGradientStatus.Success || Mesh == null || NormalizedDepths == null || InwardNormals == null)
                return null;

            int vCount = Mesh.Vertices.Count;
            int tCount = Mesh.TriangleCount;

            var dm = new DMesh3();
            dm.EnableVertexNormals(new Vector3f(0f, 0f, 1f));
            dm.EnableVertexUVs(Vector2f.Zero);
            dm.EnableVertexColors(Vector3f.Zero);
            dm.EnableTriangleGroups(0);

            for (int i = 0; i < vCount; ++i) {
                Vector2d p = Mesh.Vertices[i];
                int vid = dm.AppendVertex(new Vector3d(p.x, p.y, 0.0));
                dm.SetVertexNormal(vid, new Vector3f(0f, 0f, 1f));
                double ux = p.x * uvScale;
                double uy = p.y * uvScale;
                float fux = MathUtil.IsFinite(ux) && Math.Abs(ux) <= float.MaxValue ? (float)ux : 0f;
                float fuy = MathUtil.IsFinite(uy) && Math.Abs(uy) <= float.MaxValue ? (float)uy : 0f;
                dm.SetVertexUV(vid, new Vector2f(fux, fuy));
                Vector2d n = InwardNormals[i];
                float cr = (float)NormalizedDepths[i];
                float cg = (float)(n.x * 0.5 + 0.5);
                float cb = (float)(n.y * 0.5 + 0.5);
                dm.SetVertexColor(vid, new Vector3f(cr, cg, cb));
            }

            for (int t = 0; t < tCount; ++t) {
                int tid = dm.AppendTriangle(Mesh.Triangles[t], Mesh.TriangleLabels[t]);
                if (tid < 0)
                    throw new InvalidOperationException($"Failed to append triangle {t} to shaded DMesh3 (code {tid}).");
            }

            return dm;
        }

        static Vector2d NormalizeScaled(Vector2d v)
        {
            double maxAbs = Math.Max(Math.Abs(v.x), Math.Abs(v.y));
            if (maxAbs == 0.0) return Vector2d.Zero;
            int e = BinaryExp(maxAbs);
            double sx = ExactPoint3.ScaleB(v.x, -e);
            double sy = ExactPoint3.ScaleB(v.y, -e);
            double len = Math.Sqrt(sx * sx + sy * sy);
            return len > 0.0 ? new Vector2d(sx / len, sy / len) : Vector2d.Zero;
        }

        void ResetOutputs()
        {
            Status = PolygonGradientStatus.NotComputed;
            Error = "";
            Mesh = null;
            BoundaryDistances = null;
            NormalizedDepths = null;
            InwardNormals = null;
            MaxDepth = 0.0;
        }

        bool Fail(PolygonGradientStatus status, string error)
        {
            Status = status;
            Error = error;
            return false;
        }

        static bool TryNormalizeRing(Polygon2d poly, bool wantCcw, out Vector2d[]? normalized, out string error)
        {
            normalized = null;
            error = "";
            int n = poly.VertexCount;
            if (n < 3) {
                error = "Ring must have at least 3 vertices.";
                return false;
            }

            // Strip trailing duplicate closing vertex if present (GIS convention)
            while (n > 3 && poly[n - 1] == poly[0]) n--;

            var pts = new Vector2d[n];
            for (int i = 0; i < n; ++i) {
                Vector2d p = poly[i];
                if (!MathUtil.IsFinite(p.x) || !MathUtil.IsFinite(p.y)) {
                    error = $"Vertex {i} is non-finite.";
                    return false;
                }
                if (Math.Abs(p.x) > DelaunayMesh2.CoordinateLimit || Math.Abs(p.y) > DelaunayMesh2.CoordinateLimit) {
                    error = $"Vertex {i} exceeds DelaunayMesh2.CoordinateLimit.";
                    return false;
                }
                double x = p.x == 0.0 ? 0.0 : p.x;
                double y = p.y == 0.0 ? 0.0 : p.y;
                pts[i] = new Vector2d(x, y);
            }

            int sign = ExactTwiceAreaSign(pts);
            if (sign == 0) {
                error = "Ring has zero signed area.";
                return false;
            }

            bool isCcw = sign > 0;
            if (isCcw != wantCcw)
                Array.Reverse(pts);

            normalized = pts;
            return true;
        }

        static int ExactTwiceAreaSign(Vector2d[] pts)
        {
            int n = pts.Length;
            ExactPoint3.Decompose(pts[0].x, out BigInteger oxM, out int oxE);
            ExactPoint3.Decompose(pts[0].y, out BigInteger oyM, out int oyE);

            var dxM = new BigInteger[n];
            var dxE = new int[n];
            var dyM = new BigInteger[n];
            var dyE = new int[n];
            int minE = int.MaxValue;

            for (int i = 0; i < n; ++i) {
                ExactPoint3.Decompose(pts[i].x, out dxM[i], out dxE[i]);
                ExactPoint3.Decompose(pts[i].y, out dyM[i], out dyE[i]);
                if (!dxM[i].IsZero && dxE[i] < minE) minE = dxE[i];
                if (!dyM[i].IsZero && dyE[i] < minE) minE = dyE[i];
            }
            if (!oxM.IsZero && oxE < minE) minE = oxE;
            if (!oyM.IsZero && oyE < minE) minE = oyE;
            if (minE == int.MaxValue) return 0;

            BigInteger ox = oxM.IsZero ? BigInteger.Zero : oxM << (oxE - minE);
            BigInteger oy = oyM.IsZero ? BigInteger.Zero : oyM << (oyE - minE);
            BigInteger sum = BigInteger.Zero;

            for (int i = 1; i + 1 < n; ++i) {
                BigInteger ax = (dxM[i].IsZero ? BigInteger.Zero : dxM[i] << (dxE[i] - minE)) - ox;
                BigInteger ay = (dyM[i].IsZero ? BigInteger.Zero : dyM[i] << (dyE[i] - minE)) - oy;
                BigInteger bx = (dxM[i + 1].IsZero ? BigInteger.Zero : dxM[i + 1] << (dxE[i + 1] - minE)) - ox;
                BigInteger by = (dyM[i + 1].IsZero ? BigInteger.Zero : dyM[i + 1] << (dyE[i + 1] - minE)) - oy;
                sum += ax * by - ay * bx;
            }
            return sum.Sign;
        }

        static void AddRingToInput(ConstrainedMesh2Input input, Vector2d[] ring, bool isHole)
        {
            int start = input.Points.Count;
            var ids = new int[ring.Length];
            for (int i = 0; i < ring.Length; ++i) {
                input.Points.Add(ring[i]);
                ids[i] = start + i;
            }
            input.Rings.Add(new Mesh2Ring(ids, isHole));
        }

        static void AppendRingSegments(Vector2d[] ring, List<Vector2d> starts, List<Vector2d> ends)
        {
            int n = ring.Length;
            for (int i = 0; i < n; ++i) {
                Vector2d a = ring[i];
                Vector2d b = ring[(i + 1) % n];
                if (a != b) {
                    starts.Add(a);
                    ends.Add(b);
                }
            }
        }

        static int ComputePow2Exp(IReadOnlyList<Vector2d> verts, List<Vector2d> segA, List<Vector2d> segB)
        {
            double maxAbs = 0.0;
            for (int i = 0; i < verts.Count; ++i) {
                double ax = Math.Abs(verts[i].x), ay = Math.Abs(verts[i].y);
                if (ax > maxAbs) maxAbs = ax;
                if (ay > maxAbs) maxAbs = ay;
            }
            for (int i = 0; i < segA.Count; ++i) {
                double ax = Math.Abs(segA[i].x), ay = Math.Abs(segA[i].y);
                double bx = Math.Abs(segB[i].x), by = Math.Abs(segB[i].y);
                if (ax > maxAbs) maxAbs = ax;
                if (ay > maxAbs) maxAbs = ay;
                if (bx > maxAbs) maxAbs = bx;
                if (by > maxAbs) maxAbs = by;
            }
            if (maxAbs == 0.0) return 0;
            return BinaryExp(maxAbs);
        }

        static int BinaryExp(double x)
        {
            double ax = Math.Abs(x);
            if (ax == 0.0) return 0;
            long bits = BitConverter.DoubleToInt64Bits(ax);
            int rawExp = (int)((bits >> 52) & 0x7FFL);
            if (rawExp == 0) {
                double scaled = ExactPoint3.ScaleB(ax, 64);
                long sbits = BitConverter.DoubleToInt64Bits(scaled);
                return (int)((sbits >> 52) & 0x7FFL) - 1023 - 64;
            }
            return rawExp - 1023;
        }

        static Vector2d ScalePow2(Vector2d v, int shift)
        {
            if (shift == 0) return v;
            return new Vector2d(ExactPoint3.ScaleB(v.x, shift), ExactPoint3.ScaleB(v.y, shift));
        }

        static Vector2d ComputeUnitInwardEdgeNormal(Vector2d u, Vector2d v)
        {
            double dx = v.x - u.x;
            double dy = v.y - u.y;
            double maxAbs = Math.Max(Math.Abs(dx), Math.Abs(dy));
            if (maxAbs == 0.0) return Vector2d.Zero;
            int e = BinaryExp(maxAbs);
            double sdx = ExactPoint3.ScaleB(dx, -e);
            double sdy = ExactPoint3.ScaleB(dy, -e);
            double len = Math.Sqrt(sdx * sdx + sdy * sdy);
            if (len == 0.0) return Vector2d.Zero;
            // Left normal of CCW directed boundary edge u -> v points strictly into polygon interior
            return new Vector2d(-sdy / len, sdx / len);
        }

        static void FindNearestBruteForce(
            Vector2d p, Vector2d[] segA, Vector2d[] segB, out Vector2d bestPoint, out double bestDist)
        {
            bestPoint = p;
            bestDist = double.PositiveInfinity;
            for (int i = 0; i < segA.Length; ++i) {
                Vector2d q = ClosestPointOnSegment(p, segA[i], segB[i], out double d);
                if (d < bestDist) {
                    bestDist = d;
                    bestPoint = q;
                }
            }
            if (double.IsPositiveInfinity(bestDist)) bestDist = 0.0;
        }

        static Vector2d ClosestPointOnSegment(Vector2d p, Vector2d a, Vector2d b, out double dist)
        {
            double abx = b.x - a.x;
            double aby = b.y - a.y;
            double apx = p.x - a.x;
            double apy = p.y - a.y;
            double maxAbs = Math.Max(Math.Max(Math.Abs(abx), Math.Abs(aby)), Math.Max(Math.Abs(apx), Math.Abs(apy)));
            if (maxAbs == 0.0) {
                dist = 0.0;
                return a;
            }
            int e = BinaryExp(maxAbs);
            double sabx = ExactPoint3.ScaleB(abx, -e);
            double saby = ExactPoint3.ScaleB(aby, -e);
            double sapx = ExactPoint3.ScaleB(apx, -e);
            double sapy = ExactPoint3.ScaleB(apy, -e);

            double len2 = sabx * sabx + saby * saby;
            Vector2d closest;
            if (len2 == 0.0) {
                closest = a;
            } else {
                double t = (sapx * sabx + sapy * saby) / len2;
                if (t <= 0.0) closest = a;
                else if (t >= 1.0) closest = b;
                else closest = new Vector2d(a.x + t * abx, a.y + t * aby);
            }

            double dx = p.x - closest.x;
            double dy = p.y - closest.y;
            double dMax = Math.Max(Math.Abs(dx), Math.Abs(dy));
            if (dMax == 0.0) {
                dist = 0.0;
            } else {
                int de = BinaryExp(dMax);
                double sdx = ExactPoint3.ScaleB(dx, -de);
                double sdy = ExactPoint3.ScaleB(dy, -de);
                dist = ExactPoint3.ScaleB(Math.Sqrt(sdx * sdx + sdy * sdy), de);
            }
            return closest;
        }
    }
}
