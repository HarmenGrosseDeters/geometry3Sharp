// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#nullable enable
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Threading;
using g3.CoreMathPort;

namespace g3
{
    /// <summary>
    /// A single clipped soft-shadow penumbra wedge cast past an occluder silhouette vertex by a circular area light.
    /// <para>
    /// Geometry: represents the outer half-penumbra widening from the hard shadow ray (<see cref="HardRayHit"/>,
    /// intensity <c>1.0</c>, matching the lit core of <see cref="SoftVisibility2dResult.HardPolygon"/>) into the shadow
    /// region up to the outer tangent ray from the circular light of radius <c>r</c> (<see cref="SoftRayHit"/>,
    /// intensity <c>0.0</c>). Every vertex in <see cref="ClippedVertices"/> lies inside or on the boundary walls of
    /// the <see cref="ConstrainedMesh2"/> (clipped by exact triangular expansion so penumbra geometry never leaks
    /// through solid walls).
    /// </para>
    /// </summary>
    public readonly struct PenumbraWedge2d
    {
        /// <summary> Occluder silhouette vertex from which the penumbra originates. </summary>
        public Vector2d Corner { get; }

        /// <summary> Point where the hard ray from the eye through <see cref="Corner"/> meets the background wall. </summary>
        public Vector2d HardRayHit { get; }

        /// <summary> Point where the outer penumbra tangent ray from the circular light meets the background wall (or nearest occluder wall). </summary>
        public Vector2d SoftRayHit { get; }

        /// <summary>
        /// Counter-clockwise polygon vertices of the clipped penumbra fan, starting with <see cref="Corner"/> at index 0
        /// followed by wall-clipped boundary vertices in CCW order around <see cref="Corner"/>.
        /// </summary>
        public Vector2d[] ClippedVertices { get; }

        /// <summary>
        /// Per-vertex light intensity matching <see cref="ClippedVertices"/>: <c>0.5</c> at <see cref="Corner"/>,
        /// <c>0.0</c> along the shadow edge, <c>1.0</c> along the lit edge, interpolated linearly by angle across the wedge.
        /// </summary>
        public double[] Intensities { get; }

        /// <summary> <c>true</c> if the shadowed side lies to the left of the hard ray; <c>false</c> if to the right. </summary>
        public bool IsLeftSide { get; }

        internal PenumbraWedge2d(
            Vector2d corner,
            Vector2d hardRayHit,
            Vector2d softRayHit,
            Vector2d[] clippedVertices,
            double[] intensities,
            bool isLeftSide)
        {
            Corner = corner;
            HardRayHit = hardRayHit;
            SoftRayHit = softRayHit;
            ClippedVertices = clippedVertices;
            Intensities = intensities;
            IsLeftSide = isLeftSide;
        }
    }

    /// <summary> Result of <see cref="SoftVisibility2d.Compute"/>. </summary>
    public sealed class SoftVisibility2dResult
    {
        readonly Vector2d eye;

        /// <summary> Visibility query outcome status. </summary>
        public Visibility2dStatus Status { get; }

        /// <summary> <c>true</c> iff <see cref="Status"/> is <see cref="Visibility2dStatus.Success"/>. </summary>
        public bool Ok => Status == Visibility2dStatus.Success;

        /// <summary> Hard visibility polygon around the eye (null unless <see cref="Ok"/>). </summary>
        public Polygon2d? HardPolygon { get; }

        /// <summary> Clipped penumbra wedges cast by silhouette corners (empty when <c>lightRadius == 0</c> or not <see cref="Ok"/>). </summary>
        public IReadOnlyList<PenumbraWedge2d> Penumbras { get; }

        internal SoftVisibility2dResult(
            Visibility2dStatus status,
            Polygon2d? hardPolygon,
            IReadOnlyList<PenumbraWedge2d> penumbras,
            Vector2d eye)
        {
            Status = status;
            HardPolygon = hardPolygon;
            Penumbras = penumbras;
            this.eye = eye;
        }

        /// <summary>
        /// Emits an XY-plane <see cref="DMesh3"/> (<c>z = 0</c>, <c>+Z</c> normals) containing the lit core
        /// (<see cref="HardPolygon"/>, vertex color <c>(1, 1, 1)</c>, triangle group <c>0</c>) and all clipped
        /// penumbra wedges (vertex color <c>(intensity, intensity, intensity)</c>, triangle group <c>1</c>).
        /// Returns <c>null</c> unless <see cref="Ok"/> and <see cref="HardPolygon"/> is non-null.
        /// </summary>
        public DMesh3? ToLightMesh2d()
        {
            if (!Ok || HardPolygon == null || HardPolygon.VertexCount < 3)
                return null;

            var dm = new DMesh3();
            dm.EnableVertexNormals(new Vector3f(0f, 0f, 1f));
            dm.EnableVertexColors(new Vector3f(1f, 1f, 1f));
            dm.EnableTriangleGroups(0);

            // Group 0: star-shaped lit core fanned from eye
            int coreCenter = dm.AppendVertex(new Vector3d(eye.x, eye.y, 0.0));
            dm.SetVertexNormal(coreCenter, new Vector3f(0f, 0f, 1f));
            dm.SetVertexColor(coreCenter, new Vector3f(1f, 1f, 1f));

            int n = HardPolygon.VertexCount;
            var coreRing = new int[n];
            for (int i = 0; i < n; ++i) {
                Vector2d p = HardPolygon[i];
                int vid = dm.AppendVertex(new Vector3d(p.x, p.y, 0.0));
                dm.SetVertexNormal(vid, new Vector3f(0f, 0f, 1f));
                dm.SetVertexColor(vid, new Vector3f(1f, 1f, 1f));
                coreRing[i] = vid;
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                if (ExactPredicates.Orient2d(eye, HardPolygon[i], HardPolygon[j]) > 0)
                    dm.AppendTriangle(coreCenter, coreRing[i], coreRing[j], 0);
            }

            // Group 1: clipped penumbra wedges (separate vertices avoid non-manifold edges at shared corners)
            for (int wi = 0; wi < Penumbras.Count; ++wi) {
                PenumbraWedge2d w = Penumbras[wi];
                if (w.ClippedVertices.Length < 3) continue;

                var wVids = new int[w.ClippedVertices.Length];
                for (int k = 0; k < w.ClippedVertices.Length; ++k) {
                    Vector2d p = w.ClippedVertices[k];
                    float intensity = (float)w.Intensities[k];
                    int vid = dm.AppendVertex(new Vector3d(p.x, p.y, 0.0));
                    dm.SetVertexNormal(vid, new Vector3f(0f, 0f, 1f));
                    dm.SetVertexColor(vid, new Vector3f(intensity, intensity, intensity));
                    wVids[k] = vid;
                }
                for (int k = 1; k + 1 < w.ClippedVertices.Length; ++k) {
                    if (ExactPredicates.Orient2d(w.ClippedVertices[0], w.ClippedVertices[k], w.ClippedVertices[k + 1]) > 0)
                        dm.AppendTriangle(wVids[0], wVids[k], wVids[k + 1], 1);
                }
            }

            return dm;
        }
    }

    /// <summary>
    /// Computes 2D area-light soft visibility inside a <see cref="ConstrainedMesh2"/> by combining
    /// <see cref="Visibility2d"/> with exact triangular-expansion penumbra wedges cast from occluder silhouette corners.
    /// <para>
    /// Guarantees: deterministic and <c>2^k</c> scale-invariant (with <c>lightRadius</c> scaled by <c>2^k</c>);
    /// uses exact orientation predicates and zero platform transcendental functions; every emitted penumbra vertex
    /// is clipped strictly inside or onto the boundary walls of the mesh so shadows never leak through walls.
    /// One instance can answer many queries; it is not thread safe.
    /// </para>
    /// </summary>
    public sealed class SoftVisibility2d
    {
        readonly ConstrainedMesh2 mesh;
        readonly Visibility2d visibility;
        readonly HashSet<long> constrained = new HashSet<long>(EdgeKeyComparer.Instance);
        readonly Dictionary<Vector2d, int> wallVertexIds = new Dictionary<Vector2d, int>();
        readonly List<int>[] star;

        /// <summary> Creates a soft-visibility query object over the walls and domain of <paramref name="mesh"/>. </summary>
        /// <exception cref="ArgumentNullException"> <paramref name="mesh"/> is null. </exception>
        public SoftVisibility2d(ConstrainedMesh2 mesh)
        {
            this.mesh = mesh ?? throw new ArgumentNullException(nameof(mesh));
            visibility = new Visibility2d(mesh);

            int vCount = mesh.Vertices.Count;
            star = new List<int>[vCount];
            for (int t = 0; t < mesh.TriangleCount; ++t) {
                Index3i tr = mesh.Triangles[t];
                for (int k = 0; k < 3; ++k) {
                    int v = tr[k];
                    (star[v] ??= new List<int>()).Add(t);
                }
            }

            for (int i = 0; i < mesh.Subsegments.Count; ++i) {
                Mesh2Subsegment s = mesh.Subsegments[i];
                constrained.Add(EdgeKey(s.A, s.B));
                RegisterWallVertex(s.A);
                RegisterWallVertex(s.B);
            }

            // Also register implicit domain boundary edges if any are missing from Subsegments
            for (int t = 0; t < mesh.TriangleCount; ++t) {
                Index3i tr = mesh.Triangles[t];
                Index3i nb = mesh.Neighbours[t];
                for (int k = 0; k < 3; ++k) {
                    if (nb[k] >= 0) continue;
                    int a = tr[(k + 1) % 3];
                    int b = tr[(k + 2) % 3];
                    constrained.Add(EdgeKey(a, b));
                    RegisterWallVertex(a);
                    RegisterWallVertex(b);
                }
            }
        }

        void RegisterWallVertex(int vid)
        {
            if (vid < 0 || vid >= star.Length || star[vid] == null) return;
            Vector2d p = NormalizeZero(mesh.Vertices[vid]);
            if (!wallVertexIds.ContainsKey(p))
                wallVertexIds[p] = vid;
        }

        static Vector2d NormalizeZero(Vector2d p)
            => new Vector2d(p.x == 0.0 ? 0.0 : p.x, p.y == 0.0 ? 0.0 : p.y);

        static long EdgeKey(int a, int b)
            => a < b ? ((long)(uint)a << 32) | (uint)b : ((long)(uint)b << 32) | (uint)a;

        /// <summary>
        /// Computes the hard visibility polygon and clipped soft penumbra wedges for a circular area light centered at
        /// <paramref name="eye"/> with radius <paramref name="lightRadius"/>. At each silhouette corner at distance
        /// <c>d</c>, the effective radius is clamped to <c>min(lightRadius, 0.99 * d)</c> and the wedge is further
        /// clamped against adjacent occluder walls.
        /// </summary>
        /// <exception cref="ArgumentOutOfRangeException"> <paramref name="lightRadius"/> is negative or non-finite. </exception>
        public SoftVisibility2dResult Compute(Vector2d eye, double lightRadius)
        {
            if (double.IsNaN(lightRadius) || double.IsInfinity(lightRadius) || lightRadius < 0.0)
                throw new ArgumentOutOfRangeException(nameof(lightRadius), "lightRadius must be finite and non-negative.");

            Visibility2dResult hard = visibility.Compute(eye);
            if (!hard.Ok || hard.Polygon == null)
                return new SoftVisibility2dResult(hard.Status, null, Array.Empty<PenumbraWedge2d>(), eye);

            if (lightRadius == 0.0 || hard.Polygon.VertexCount < 3)
                return new SoftVisibility2dResult(Visibility2dStatus.Success, hard.Polygon, Array.Empty<PenumbraWedge2d>(), eye);

            Polygon2d poly = hard.Polygon;
            int n = poly.VertexCount;
            var penumbras = new List<PenumbraWedge2d>();

            for (int i = 0; i < n; ++i) {
                Vector2d pa = poly[i];
                Vector2d pb = poly[(i + 1) % n];

                double da = ScaledDist(eye, pa);
                double db = ScaledDist(eye, pb);
                if (da == 0.0 || db == 0.0) continue;

                // Identify jump edges where one endpoint is strictly closer than the other
                bool aCloser = da < db;
                double dClose = aCloser ? da : db;
                double dFar = aCloser ? db : da;
                if (!(dFar > dClose * (1.0 + 1e-10))) continue;

                Vector2d corner = aCloser ? pa : pb;
                Vector2d farHit = aCloser ? pb : pa;
                if (!wallVertexIds.TryGetValue(NormalizeZero(corner), out int cid)) continue;
                if (wallVertexIds.TryGetValue(NormalizeZero(farHit), out int hid) && constrained.Contains(EdgeKey(cid, hid)))
                    continue;

                Vector2d eyeToC = ScaledDiffNormalized(eye, corner, out _);
                Vector2d cToH = ScaledDiffNormalized(corner, farHit, out _);
                if (eyeToC == Vector2d.Zero || cToH == Vector2d.Zero) continue;

                // Must continue forward past corner along sight ray from eye
                if (eyeToC.Dot(cToH) <= 0.999999) continue;
                double alignCross = Math.Abs(eyeToC.x * cToH.y - eyeToC.y * cToH.x);
                if (alignCross > 1e-6) continue;

                // On CCW HardPolygon around eye:
                // - edge H -> C (bCloser): shadow is to the LEFT of ray eye -> C -> H
                // - edge C -> H (aCloser): shadow is to the RIGHT of ray eye -> C -> H
                bool isLeftSide = !aCloser;

                double r = Math.Min(lightRadius, 0.99 * dClose);
                if (!(r > 0.0)) continue;

                // Exact algebraic circle-tangent direction (pure Sqrt, zero trig):
                // perp points LEFT of eyeToC. Shadow on LEFT rotates eyeToC CCW; on RIGHT rotates CW.
                double sinT = r / dClose;
                if (sinT >= 1.0) sinT = 0.99;
                double cosT = Math.Sqrt(1.0 - sinT * sinT);
                Vector2d perp = new Vector2d(-eyeToC.y, eyeToC.x);
                Vector2d hardDir = corner - eye;
                Vector2d softDir = isLeftSide
                    ? cosT * eyeToC + sinT * perp
                    : cosT * eyeToC - sinT * perp;

                if (TryBuildPenumbraWedge(cid, corner, hardDir, softDir, isLeftSide, out PenumbraWedge2d wedge))
                    penumbras.Add(wedge);
            }

            return new SoftVisibility2dResult(Visibility2dStatus.Success, poly, penumbras, eye);
        }

        int Open(int t, int k)
        {
            Index3i tr = mesh.Triangles[t];
            if (constrained.Contains(EdgeKey(tr[k], tr[(k + 1) % 3]))) return -1;
            return mesh.Neighbours[t][(k + 2) % 3];
        }

        int LocalIndex(int t, int vid)
        {
            Index3i tr = mesh.Triangles[t];
            if (tr.a == vid) return 0;
            if (tr.b == vid) return 1;
            return 2;
        }

        readonly struct RayDir
        {
            public readonly Vector2d Dir;
            public readonly Vector2d Vertex;
            public readonly bool IsVertex;

            public RayDir(Vector2d dir) { Dir = dir; Vertex = Vector2d.Zero; IsVertex = false; }
            public static RayDir ToVertex(Vector2d v) => new RayDir(Vector2d.Zero, v, true);
            RayDir(Vector2d dir, Vector2d vertex, bool isVertex) { Dir = dir; Vertex = vertex; IsVertex = isVertex; }

            public Vector2d DirectionFrom(Vector2d origin) => IsVertex ? Vertex - origin : Dir;
        }

        struct WedgeWindow
        {
            public int Triangle;
            public int Edge;
            public RayDir Right;
            public RayDir Left;
        }

        bool TryBuildPenumbraWedge(
            int cid, Vector2d corner, Vector2d hardDir, Vector2d softDir, bool isLeftSide, out PenumbraWedge2d wedge)
        {
            wedge = default;
            List<int>? inc = star[cid];
            if (inc == null || inc.Count == 0) return false;

            var hardRay = new RayDir(hardDir);
            var softRay = new RayDir(softDir);

            // Collect contiguous open fan of triangles starting at hardRay and sweeping into the shadow side
            var fan = new List<WedgeWindow>();
            if (isLeftSide) {
                int startTri = FindStartTriangleCCW(inc, cid, corner, hardRay);
                if (startTri < 0) return false;

                int cur = startTri;
                RayDir curRight = hardRay;
                var visited = new HashSet<int>();
                while (visited.Add(cur)) {
                    int k = LocalIndex(cur, cid);
                    Index3i tr = mesh.Triangles[cur];
                    Vector2d vb = mesh.Vertices[tr[(k + 2) % 3]];
                    int oppEdge = (k + 1) % 3;

                    int leftCross = OrientRay(corner, softRay, vb);
                    if (leftCross >= 0) {
                        // softRay falls inside or on the left boundary of this triangle
                        RayDir curLeft = leftCross == 0 ? RayDir.ToVertex(vb) : softRay;
                        if (OrientRays(corner, curRight, curLeft) > 0)
                            fan.Add(new WedgeWindow { Triangle = cur, Edge = oppEdge, Right = curRight, Left = curLeft });
                        break;
                    }

                    // Whole remainder of this triangle lies inside [curRight, softRay]
                    RayDir nextEdgeRay = RayDir.ToVertex(vb);
                    if (OrientRays(corner, curRight, nextEdgeRay) > 0)
                        fan.Add(new WedgeWindow { Triangle = cur, Edge = oppEdge, Right = curRight, Left = nextEdgeRay });

                    int nextTri = Open(cur, (k + 2) % 3);
                    if (nextTri < 0) break; // clamped strictly at occluder wall
                    cur = nextTri;
                    curRight = nextEdgeRay;
                }
            } else {
                // Sweep CW from hardRay toward softRay, then reverse into CCW order
                int startTri = FindStartTriangleCW(inc, cid, corner, hardRay);
                if (startTri < 0) return false;

                int cur = startTri;
                RayDir curLeft = hardRay;
                var visited = new HashSet<int>();
                while (visited.Add(cur)) {
                    int k = LocalIndex(cur, cid);
                    Index3i tr = mesh.Triangles[cur];
                    Vector2d va = mesh.Vertices[tr[(k + 1) % 3]];
                    int oppEdge = (k + 1) % 3;

                    int rightCross = OrientRay(corner, softRay, va);
                    if (rightCross <= 0) {
                        RayDir curRight = rightCross == 0 ? RayDir.ToVertex(va) : softRay;
                        if (OrientRays(corner, curRight, curLeft) > 0)
                            fan.Add(new WedgeWindow { Triangle = cur, Edge = oppEdge, Right = curRight, Left = curLeft });
                        break;
                    }

                    RayDir nextEdgeRay = RayDir.ToVertex(va);
                    if (OrientRays(corner, nextEdgeRay, curLeft) > 0)
                        fan.Add(new WedgeWindow { Triangle = cur, Edge = oppEdge, Right = nextEdgeRay, Left = curLeft });

                    int nextTri = Open(cur, k);
                    if (nextTri < 0) break; // clamped strictly at occluder wall
                    cur = nextTri;
                    curLeft = nextEdgeRay;
                }
                fan.Reverse();
            }

            if (fan.Count == 0) return false;

            var boundaryPts = new List<Vector2d>();
            var stack = new Stack<WedgeWindow>();
            for (int fi = 0; fi < fan.Count; ++fi) {
                stack.Push(fan[fi]);
                while (stack.Count > 0)
                    ExpandCone(corner, stack.Pop(), stack, boundaryPts);
            }

            var cleaned = DeduplicateConsecutive(boundaryPts);
            if (cleaned.Count < 2) return false;

            // Ensure overall CCW wedge has positive span (power-of-two scaled so 2^-540 does not underflow)
            Vector2d hardHit = isLeftSide ? cleaned[0] : cleaned[cleaned.Count - 1];
            Vector2d softHit = isLeftSide ? cleaned[cleaned.Count - 1] : cleaned[0];
            Vector2d dRight = ScaledDiffNormalized(corner, cleaned[0], out _);
            Vector2d dLeft = ScaledDiffNormalized(corner, cleaned[cleaned.Count - 1], out _);
            if (dRight == Vector2d.Zero || dLeft == Vector2d.Zero) return false;
            double totalAngle = CoreMath.Atan2(dRight.x * dLeft.y - dRight.y * dLeft.x, dRight.x * dLeft.x + dRight.y * dLeft.y);
            if (!(totalAngle > 0.0)) return false;

            int count = cleaned.Count + 1;
            var verts = new Vector2d[count];
            var intensities = new double[count];
            verts[0] = corner;
            intensities[0] = 0.5;

            Vector2d shadowDir = ScaledDiffNormalized(corner, softHit, out _);
            Vector2d litDir = ScaledDiffNormalized(corner, hardHit, out _);
            double wedgeAngle = Math.Abs(CoreMath.Atan2(
                shadowDir.x * litDir.y - shadowDir.y * litDir.x,
                shadowDir.x * litDir.x + shadowDir.y * litDir.y));

            for (int i = 0; i < cleaned.Count; ++i) {
                verts[i + 1] = cleaned[i];
                if (i == 0) {
                    intensities[i + 1] = isLeftSide ? 1.0 : 0.0;
                } else if (i == cleaned.Count - 1) {
                    intensities[i + 1] = isLeftSide ? 0.0 : 1.0;
                } else if (wedgeAngle > 0.0) {
                    Vector2d di = ScaledDiffNormalized(corner, cleaned[i], out _);
                    double ang = Math.Abs(CoreMath.Atan2(
                        shadowDir.x * di.y - shadowDir.y * di.x,
                        shadowDir.x * di.x + shadowDir.y * di.y));
                    double alpha = ang / wedgeAngle;
                    if (alpha < 0.0) alpha = 0.0;
                    else if (alpha > 1.0) alpha = 1.0;
                    intensities[i + 1] = alpha;
                } else {
                    intensities[i + 1] = 0.5;
                }
            }

            wedge = new PenumbraWedge2d(corner, hardHit, softHit, verts, intensities, isLeftSide);
            return true;
        }

        int FindStartTriangleCCW(List<int> inc, int cid, Vector2d corner, RayDir ray)
        {
            for (int i = 0; i < inc.Count; ++i) {
                int t = inc[i];
                int k = LocalIndex(t, cid);
                Index3i tr = mesh.Triangles[t];
                Vector2d va = mesh.Vertices[tr[(k + 1) % 3]];
                Vector2d vb = mesh.Vertices[tr[(k + 2) % 3]];
                // ray lies in [va, vb): OrientRay(ray, va) <= 0 and OrientRay(ray, vb) > 0
                if (OrientRay(corner, ray, va) <= 0 && OrientRay(corner, ray, vb) > 0)
                    return t;
            }
            return -1;
        }

        int FindStartTriangleCW(List<int> inc, int cid, Vector2d corner, RayDir ray)
        {
            for (int i = 0; i < inc.Count; ++i) {
                int t = inc[i];
                int k = LocalIndex(t, cid);
                Index3i tr = mesh.Triangles[t];
                Vector2d va = mesh.Vertices[tr[(k + 1) % 3]];
                Vector2d vb = mesh.Vertices[tr[(k + 2) % 3]];
                // ray lies in (va, vb]: OrientRay(ray, va) < 0 and OrientRay(ray, vb) >= 0
                if (OrientRay(corner, ray, va) < 0 && OrientRay(corner, ray, vb) >= 0)
                    return t;
            }
            return -1;
        }

        void ExpandCone(Vector2d origin, WedgeWindow w, Stack<WedgeWindow> stack, List<Vector2d> points)
        {
            Index3i tr = mesh.Triangles[w.Triangle];
            int ia = tr[w.Edge];
            int ib = tr[(w.Edge + 1) % 3];
            Vector2d a = mesh.Vertices[ia];
            Vector2d b = mesh.Vertices[ib];

            int n = Open(w.Triangle, w.Edge);
            if (n < 0) {
                Vector2d insideRef = mesh.Vertices[tr[(w.Edge + 2) % 3]];
                Vector2d pRight = OrientRay(origin, w.Right, a) < 0 ? HitWall(origin, w.Right.DirectionFrom(origin), a, b, insideRef) : a;
                Vector2d pLeft = OrientRay(origin, w.Left, b) > 0 ? HitWall(origin, w.Left.DirectionFrom(origin), a, b, insideRef) : b;
                points.Add(pRight);
                points.Add(pLeft);
                return;
            }

            Index3i tn = mesh.Triangles[n];
            int j = 0;
            while (!(tn[j] == ib && tn[(j + 1) % 3] == ia)) ++j;
            Vector2d v = mesh.Vertices[tn[(j + 2) % 3]];

            bool rightOfCone = OrientRay(origin, w.Right, v) <= 0;
            bool leftOfCone = OrientRay(origin, w.Left, v) >= 0;

            RayDir vRay = RayDir.ToVertex(v);
            // Push left first so stack pops right first (CCW output order)
            if (!leftOfCone)
                PushCone(origin, n, (j + 2) % 3, v, b, rightOfCone ? w.Right : vRay, w.Left, stack);
            if (!rightOfCone)
                PushCone(origin, n, (j + 1) % 3, a, v, w.Right, leftOfCone ? w.Left : vRay, stack);
        }

        static void PushCone(
            Vector2d origin, int t, int k, Vector2d s, Vector2d e, RayDir coneRight, RayDir coneLeft, Stack<WedgeWindow> stack)
        {
            RayDir right = OrientRay(origin, coneRight, s) > 0 ? RayDir.ToVertex(s) : coneRight;
            RayDir left = OrientRay(origin, coneLeft, e) < 0 ? RayDir.ToVertex(e) : coneLeft;
            if (OrientRays(origin, right, left) <= 0) return;
            stack.Push(new WedgeWindow { Triangle = t, Edge = k, Right = right, Left = left });
        }

        static int OrientRay(Vector2d origin, RayDir ray, Vector2d target)
        {
            if (ray.IsVertex)
                return ExactPredicates.Orient2d(origin, ray.Vertex, target);
            return ExactCrossSign(ray.Dir, target, origin);
        }

        static int OrientRays(Vector2d origin, RayDir a, RayDir b)
        {
            if (a.IsVertex && b.IsVertex)
                return ExactPredicates.Orient2d(origin, a.Vertex, b.Vertex);
            if (a.IsVertex)
                return -OrientRay(origin, b, a.Vertex);
            if (b.IsVertex)
                return OrientRay(origin, a, b.Vertex);
            return ExactCrossDirSign(a.Dir, b.Dir);
        }

        /// <summary> Exact sign of cross(dir, target - origin). </summary>
        static int ExactCrossSign(Vector2d dir, Vector2d target, Vector2d origin)
        {
            double bx = target.x - origin.x;
            double by = target.y - origin.y;
            double p1 = dir.x * by;
            double p2 = dir.y * bx;
            double det = p1 - p2;
            double mag = Math.Abs(p1) + Math.Abs(p2);
            if (MathUtil.IsFinite(mag) && mag > 1e-260 && Math.Abs(det) > mag * 1e-12)
                return det > 0.0 ? 1 : -1;

            ExactPoint3.Decompose(dir.x, out BigInteger dxM, out int dxE);
            ExactPoint3.Decompose(dir.y, out BigInteger dyM, out int dyE);
            ExactPoint3.Decompose(target.x, out BigInteger txM, out int txE);
            ExactPoint3.Decompose(target.y, out BigInteger tyM, out int tyE);
            ExactPoint3.Decompose(origin.x, out BigInteger oxM, out int oxE);
            ExactPoint3.Decompose(origin.y, out BigInteger oyM, out int oyE);

            int minE = int.MaxValue;
            if (!txM.IsZero && txE < minE) minE = txE;
            if (!tyM.IsZero && tyE < minE) minE = tyE;
            if (!oxM.IsZero && oxE < minE) minE = oxE;
            if (!oyM.IsZero && oyE < minE) minE = oyE;
            if (minE == int.MaxValue) return 0;

            BigInteger tqx = (txM.IsZero ? BigInteger.Zero : txM << (txE - minE)) - (oxM.IsZero ? BigInteger.Zero : oxM << (oxE - minE));
            BigInteger tqy = (tyM.IsZero ? BigInteger.Zero : tyM << (tyE - minE)) - (oyM.IsZero ? BigInteger.Zero : oyM << (oyE - minE));

            int dMinE = int.MaxValue;
            if (!dxM.IsZero && dxE < dMinE) dMinE = dxE;
            if (!dyM.IsZero && dyE < dMinE) dMinE = dyE;
            if (dMinE == int.MaxValue) return 0;

            BigInteger dqx = dxM.IsZero ? BigInteger.Zero : dxM << (dxE - dMinE);
            BigInteger dqy = dyM.IsZero ? BigInteger.Zero : dyM << (dyE - dMinE);
            return (dqx * tqy - dqy * tqx).Sign;
        }

        /// <summary> Exact sign of cross(a, b). </summary>
        static int ExactCrossDirSign(Vector2d a, Vector2d b)
        {
            double p1 = a.x * b.y;
            double p2 = a.y * b.x;
            double det = p1 - p2;
            double mag = Math.Abs(p1) + Math.Abs(p2);
            if (MathUtil.IsFinite(mag) && mag > 1e-260 && Math.Abs(det) > mag * 1e-13)
                return det > 0.0 ? 1 : -1;

            ExactPoint3.Decompose(a.x, out BigInteger axM, out int axE);
            ExactPoint3.Decompose(a.y, out BigInteger ayM, out int ayE);
            ExactPoint3.Decompose(b.x, out BigInteger bxM, out int bxE);
            ExactPoint3.Decompose(b.y, out BigInteger byM, out int byE);

            int minE = int.MaxValue;
            if (!axM.IsZero && axE < minE) minE = axE;
            if (!ayM.IsZero && ayE < minE) minE = ayE;
            if (!bxM.IsZero && bxE < minE) minE = bxE;
            if (!byM.IsZero && byE < minE) minE = byE;
            if (minE == int.MaxValue) return 0;

            BigInteger ax = axM.IsZero ? BigInteger.Zero : axM << (axE - minE);
            BigInteger ay = ayM.IsZero ? BigInteger.Zero : ayM << (ayE - minE);
            BigInteger bx = bxM.IsZero ? BigInteger.Zero : bxM << (bxE - minE);
            BigInteger by = byM.IsZero ? BigInteger.Zero : byM << (byE - minE);
            return (ax * by - ay * bx).Sign;
        }

        static Vector2d HitWall(Vector2d origin, Vector2d dir, Vector2d a, Vector2d b, Vector2d insideRef)
        {
            Vector2d e = b - a;
            Vector2d f = a - origin;
            double maxAbs = Math.Max(
                Math.Max(Math.Max(Math.Abs(dir.x), Math.Abs(dir.y)), Math.Max(Math.Abs(e.x), Math.Abs(e.y))),
                Math.Max(Math.Abs(f.x), Math.Abs(f.y)));
            if (maxAbs == 0.0) return a;

            int exp = BinaryExp(maxAbs);
            double sdx = ExactPoint3.ScaleB(dir.x, -exp), sdy = ExactPoint3.ScaleB(dir.y, -exp);
            double sex = ExactPoint3.ScaleB(e.x, -exp), sey = ExactPoint3.ScaleB(e.y, -exp);
            double sfx = ExactPoint3.ScaleB(f.x, -exp), sfy = ExactPoint3.ScaleB(f.y, -exp);
            double den = sdx * sey - sdy * sex;
            if (den == 0.0) return a;
            double u = -(sdx * sfy - sdy * sfx) / den;
            if (u <= 0.0) return a;
            if (u >= 1.0) return b;

            Vector2d hit = new Vector2d(a.x + u * e.x, a.y + u * e.y);
            // If binary64 rounding pushed hit half a ULP outside wall (a, b), step toward insideRef along either axis
            if (ExactPredicates.Orient2d(a, b, hit) < 0) {
                bool preferX = Math.Abs(e.y) >= Math.Abs(e.x);
                for (int step = 0; step < 8 && ExactPredicates.Orient2d(a, b, hit) < 0; ++step) {
                    double candX = NudgeToward(hit.x, insideRef.x);
                    double candY = NudgeToward(hit.y, insideRef.y);
                    bool xMoved = candX != hit.x;
                    bool yMoved = candY != hit.y;
                    if (!xMoved && !yMoved) break;

                    Vector2d first = preferX ? new Vector2d(candX, hit.y) : new Vector2d(hit.x, candY);
                    Vector2d second = preferX ? new Vector2d(hit.x, candY) : new Vector2d(candX, hit.y);
                    if ((preferX ? xMoved : yMoved) && ExactPredicates.Orient2d(a, b, first) >= 0) {
                        hit = first;
                        break;
                    }
                    if ((preferX ? yMoved : xMoved) && ExactPredicates.Orient2d(a, b, second) >= 0) {
                        hit = second;
                        break;
                    }
                    hit = (xMoved && yMoved) ? new Vector2d(candX, candY) : (xMoved ? first : second);
                }

                if (ExactPredicates.Orient2d(a, b, hit) < 0 ||
                    ExactPredicates.Orient2d(b, insideRef, hit) < 0 ||
                    ExactPredicates.Orient2d(insideRef, a, hit) < 0) {
                    hit = ScaledDist(hit, a) <= ScaledDist(hit, b) ? a : b;
                }
            }
            return hit;
        }

        static double NudgeToward(double x, double target)
        {
            if (x == target || !MathUtil.IsFinite(x)) return x;
            long bits = BitConverter.DoubleToInt64Bits(x);
            if (x == 0.0) return target > 0.0 ? double.Epsilon : -double.Epsilon;
            bool inc = target > x;
            if ((bits >= 0) == inc) bits++;
            else bits--;
            return BitConverter.Int64BitsToDouble(bits);
        }

        static List<Vector2d> DeduplicateConsecutive(List<Vector2d> pts)
        {
            var result = new List<Vector2d>(pts.Count);
            for (int i = 0; i < pts.Count; ++i) {
                if (result.Count == 0 || result[result.Count - 1] != pts[i])
                    result.Add(pts[i]);
            }
            return result;
        }

        static double ScaledDist(Vector2d a, Vector2d b)
        {
            double dx = b.x - a.x;
            double dy = b.y - a.y;
            double maxAbs = Math.Max(Math.Abs(dx), Math.Abs(dy));
            if (maxAbs == 0.0) return 0.0;
            int exp = BinaryExp(maxAbs);
            double sx = ExactPoint3.ScaleB(dx, -exp);
            double sy = ExactPoint3.ScaleB(dy, -exp);
            return ExactPoint3.ScaleB(Math.Sqrt(sx * sx + sy * sy), exp);
        }

        static Vector2d ScaledDiffNormalized(Vector2d a, Vector2d b, out double length)
        {
            double dx = b.x - a.x;
            double dy = b.y - a.y;
            double maxAbs = Math.Max(Math.Abs(dx), Math.Abs(dy));
            if (maxAbs == 0.0) {
                length = 0.0;
                return Vector2d.Zero;
            }
            int exp = BinaryExp(maxAbs);
            double sx = ExactPoint3.ScaleB(dx, -exp);
            double sy = ExactPoint3.ScaleB(dy, -exp);
            double slen = Math.Sqrt(sx * sx + sy * sy);
            length = ExactPoint3.ScaleB(slen, exp);
            return slen > 0.0 ? new Vector2d(sx / slen, sy / slen) : Vector2d.Zero;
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
    }

    /// <summary> A single exact convex directional light-shaft slab inside the query bounds. </summary>
    public readonly struct LightShaft2d
    {
        /// <summary> Counter-clockwise convex polygon (quad or triangle) of the lit shaft. </summary>
        public Polygon2d Polygon { get; }

        /// <summary> Minimum distance along the light direction measured from the entry boundary of the query box. </summary>
        public double MinAlongRay { get; }

        /// <summary> Maximum distance along the light direction measured from the entry boundary of the query box. </summary>
        public double MaxAlongRay { get; }

        /// <summary> Perpendicular width of the shaft slab across the light direction. </summary>
        public double Width { get; }

        internal LightShaft2d(Polygon2d polygon, double minAlongRay, double maxAlongRay, double width)
        {
            Polygon = polygon;
            MinAlongRay = minAlongRay;
            MaxAlongRay = maxAlongRay;
            Width = width;
        }
    }

    /// <summary>
    /// Computes exact directional canopy light-shaft (god-ray) polygons clipped to an <see cref="AxisAlignedBox2d"/>
    /// against occluder segments and polygons by critical-coordinate slab sweeping.
    /// <para>
    /// Guarantees: deterministic and <c>2^k</c> scale-invariant; zero platform transcendental calls; handles
    /// overlapping and crossing occluders by splitting slabs at exact segment crossings. Instances may be reused
    /// across calls to <see cref="Compute"/>; instances are not thread safe.
    /// </para>
    /// </summary>
    public sealed class DirectionalLightShafts2d
    {
        /// <summary> Maximum number of elementary sub-slabs processed by <see cref="Compute"/> before refusing with an error. </summary>
        public const int MaxProcessedSlabs = 100_000;

        Vector2d lastDir;
        Vector2d lastPerp;
        Vector2d lastOrigin;
        double lastSMin;
        double lastSpanS;

        /// <summary> Rectangular clipping region for emitted light shafts. </summary>
        public AxisAlignedBox2d Bounds { get; set; }

        /// <summary> Direction in which parallel light rays travel (from light source into shadow). </summary>
        public Vector2d LightDirection { get; set; } = new Vector2d(0.0, -1.0);

        /// <summary> Optional open occluder line segments blocking the directional light. </summary>
        public IReadOnlyList<Segment2d>? OccluderSegments { get; set; }

        /// <summary> Optional closed occluder polygons whose boundary edges and interiors block the directional light. </summary>
        public IReadOnlyList<Polygon2d>? OccluderPolygons { get; set; }

        /// <summary> Optional cancellation token checked during computation. </summary>
        public CancellationToken Cancellation { get; set; } = default;

        /// <summary> <c>true</c> iff the most recent <see cref="Compute"/> call succeeded. </summary>
        public bool Ok { get; private set; }

        /// <summary> Error message when <see cref="Ok"/> is <c>false</c>. </summary>
        public string Error { get; private set; } = "";

        /// <summary> Exact convex lit shaft polygons produced by the most recent <see cref="Compute"/> call. </summary>
        public IReadOnlyList<LightShaft2d> Shafts { get; private set; } = Array.Empty<LightShaft2d>();

        /// <summary> Computes (or recomputes) the exact directional light shafts. Resets all outputs on each call. </summary>
        public bool Compute()
        {
            Ok = false;
            Error = "";
            Shafts = Array.Empty<LightShaft2d>();
            lastDir = Vector2d.Zero;
            lastPerp = Vector2d.Zero;
            lastOrigin = Vector2d.Zero;
            lastSMin = 0.0;
            lastSpanS = 0.0;

            if (Cancellation.IsCancellationRequested) {
                Error = "Computation was cancelled.";
                return false;
            }

            if (!MathUtil.IsFinite(Bounds.Min.x) || !MathUtil.IsFinite(Bounds.Min.y) ||
                !MathUtil.IsFinite(Bounds.Max.x) || !MathUtil.IsFinite(Bounds.Max.y) ||
                Bounds.Min.x >= Bounds.Max.x || Bounds.Min.y >= Bounds.Max.y) {
                Error = "Bounds must be finite and have strictly positive width and height.";
                return false;
            }

            if (!MathUtil.IsFinite(Bounds.Max.x - Bounds.Min.x) || !MathUtil.IsFinite(Bounds.Max.y - Bounds.Min.y)) {
                Error = "Bounds dimensions overflow finite double range.";
                return false;
            }

            if (!MathUtil.IsFinite(LightDirection.x) || !MathUtil.IsFinite(LightDirection.y)) {
                Error = "LightDirection must be finite.";
                return false;
            }

            Vector2d dir = NormalizeScaled(LightDirection);
            if (dir == Vector2d.Zero) {
                Error = "LightDirection must be non-zero.";
                return false;
            }

            // Right-handed frame (perp, dir): perp x dir = +1
            Vector2d perp = new Vector2d(dir.y, -dir.x);
            Vector2d origin = new Vector2d(0.5 * Bounds.Min.x + 0.5 * Bounds.Max.x, 0.5 * Bounds.Min.y + 0.5 * Bounds.Max.y);
            if (!MathUtil.IsFinite(origin.x) || !MathUtil.IsFinite(origin.y)) {
                Error = "Bounds center overflows finite double range.";
                return false;
            }

            // Collect box edges in (u, s) frame
            Vector2d[] boxCorners = {
                new Vector2d(Bounds.Min.x, Bounds.Min.y),
                new Vector2d(Bounds.Max.x, Bounds.Min.y),
                new Vector2d(Bounds.Max.x, Bounds.Max.y),
                new Vector2d(Bounds.Min.x, Bounds.Max.y)
            };

            var boxSegs = new List<USeg>(4);
            var critU = new List<double>();
            double uMin = double.PositiveInfinity, uMax = double.NegativeInfinity;
            double sMin = double.PositiveInfinity, sMax = double.NegativeInfinity;

            for (int i = 0; i < 4; ++i) {
                Vector2d p = boxCorners[i] - origin;
                double u = p.Dot(perp);
                double s = p.Dot(dir);
                if (!MathUtil.IsFinite(p.x) || !MathUtil.IsFinite(p.y) || !MathUtil.IsFinite(u) || !MathUtil.IsFinite(s)) {
                    Error = "Bounds overflow in light-direction frame.";
                    return false;
                }
                critU.Add(u);
                if (u < uMin) uMin = u;
                if (u > uMax) uMax = u;
                if (s < sMin) sMin = s;
                if (s > sMax) sMax = s;
            }
            double uSpan = uMax - uMin;
            double sSpan = sMax - sMin;
            if (!MathUtil.IsFinite(uSpan) || !MathUtil.IsFinite(sSpan) || !(uSpan > 0.0) || !(sSpan > 0.0)) {
                Error = "Bounds degenerate or overflow along LightDirection.";
                return false;
            }

            for (int i = 0; i < 4; ++i) {
                Vector2d a = boxCorners[i] - origin;
                Vector2d b = boxCorners[(i + 1) % 4] - origin;
                AddUSeg(a.Dot(perp), a.Dot(dir), b.Dot(perp), b.Dot(dir), boxSegs, uSpan);
            }

            var occSegs = new List<USeg>();
            var occPolys = new List<Vector2d[]>();

            if (OccluderSegments != null) {
                for (int i = 0; i < OccluderSegments.Count; ++i) {
                    if ((i & 255) == 0 && Cancellation.IsCancellationRequested) {
                        Error = "Computation was cancelled.";
                        return false;
                    }
                    Segment2d seg = OccluderSegments[i];
                    Vector2d a = seg.P0;
                    Vector2d b = seg.P1;
                    if (!MathUtil.IsFinite(a.x) || !MathUtil.IsFinite(a.y) || !MathUtil.IsFinite(b.x) || !MathUtil.IsFinite(b.y)) {
                        Error = $"OccluderSegments[{i}] contains non-finite coordinates.";
                        return false;
                    }
                    if (!MathUtil.IsFinite(b.x - a.x) || !MathUtil.IsFinite(b.y - a.y)) {
                        Error = $"OccluderSegments[{i}] overflows finite double range.";
                        return false;
                    }
                    if (ClipSegmentToBox(a, b, Bounds, out Vector2d ca, out Vector2d cb)) {
                        double ua = (ca - origin).Dot(perp), sa = (ca - origin).Dot(dir);
                        double ub = (cb - origin).Dot(perp), sb = (cb - origin).Dot(dir);
                        if (!MathUtil.IsFinite(ua) || !MathUtil.IsFinite(sa) || !MathUtil.IsFinite(ub) || !MathUtil.IsFinite(sb)) {
                            Error = $"OccluderSegments[{i}] overflows in light-direction frame.";
                            return false;
                        }
                        if (AddUSeg(ua, sa, ub, sb, occSegs, uSpan)) {
                            critU.Add(ua);
                            critU.Add(ub);
                        }
                    }
                }
            }

            if (OccluderPolygons != null) {
                for (int pi = 0; pi < OccluderPolygons.Count; ++pi) {
                    if (Cancellation.IsCancellationRequested) {
                        Error = "Computation was cancelled.";
                        return false;
                    }
                    Polygon2d? poly = OccluderPolygons[pi];
                    if (poly == null || poly.VertexCount < 2) continue;
                    int vc = poly.VertexCount;
                    var pts = new Vector2d[vc];
                    for (int vi = 0; vi < vc; ++vi) {
                        Vector2d p = poly[vi];
                        if (!MathUtil.IsFinite(p.x) || !MathUtil.IsFinite(p.y)) {
                            Error = $"OccluderPolygons[{pi}][{vi}] contains non-finite coordinates.";
                            return false;
                        }
                        pts[vi] = p;
                    }
                    if (vc >= 3) occPolys.Add(pts);

                    for (int vi = 0; vi < vc; ++vi) {
                        Vector2d a = pts[vi];
                        Vector2d b = pts[(vi + 1) % vc];
                        if (!MathUtil.IsFinite(b.x - a.x) || !MathUtil.IsFinite(b.y - a.y)) {
                            Error = $"OccluderPolygons[{pi}] edge {vi} overflows finite double range.";
                            return false;
                        }
                        if (ClipSegmentToBox(a, b, Bounds, out Vector2d ca, out Vector2d cb)) {
                            double ua = (ca - origin).Dot(perp), sa = (ca - origin).Dot(dir);
                            double ub = (cb - origin).Dot(perp), sb = (cb - origin).Dot(dir);
                            if (!MathUtil.IsFinite(ua) || !MathUtil.IsFinite(sa) || !MathUtil.IsFinite(ub) || !MathUtil.IsFinite(sb)) {
                                Error = $"OccluderPolygons[{pi}] edge {vi} overflows in light-direction frame.";
                                return false;
                            }
                            // Always keep polygon edge u coordinates even when parallel to LightDirection
                            // (e.g. a vertical column spanning top-to-bottom of Bounds)
                            critU.Add(ua);
                            critU.Add(ub);
                            AddUSeg(ua, sa, ub, sb, occSegs, uSpan);
                        }
                    }
                }
            }

            critU.Sort();
            double uEps = 1e-12 * uSpan;
            var uniqueU = new List<double>(critU.Count);
            for (int i = 0; i < critU.Count; ++i) {
                double u = critU[i];
                if (u < uMin - uEps || u > uMax + uEps) continue;
                if (u < uMin) u = uMin;
                else if (u > uMax) u = uMax;
                if (uniqueU.Count == 0 || u - uniqueU[uniqueU.Count - 1] > uEps)
                    uniqueU.Add(u);
            }

            var shafts = new List<LightShaft2d>();
            double sEps = 1e-12 * sSpan;
            int processedSlabs = 0;

            for (int ui = 0; ui + 1 < uniqueU.Count; ++ui) {
                if (Cancellation.IsCancellationRequested) {
                    Error = "Computation was cancelled.";
                    return false;
                }
                double slabU0 = uniqueU[ui];
                double slabU1 = uniqueU[ui + 1];
                if (!(slabU1 - slabU0 > uEps)) continue;

                double slabMid = 0.5 * (slabU0 + slabU1);
                if (!EvalBoxBounds(boxSegs, slabU0, slabU1, slabMid, out double entry0, out double entry1, out double exit0, out double exit1))
                    continue;

                // Check if ray entry midpoint lies strictly inside a solid occluder polygon
                if (occPolys.Count > 0) {
                    double entryMid = 0.5 * (entry0 + entry1);
                    Vector2d probe = origin + slabMid * perp + (entryMid + sEps * 10.0) * dir;
                    if (IsInsideAnyPolygon(probe, occPolys))
                        continue;
                }

                var entryLine = new USeg(slabU0, entry0, slabU1, entry1);
                var exitLine = new USeg(slabU0, exit0, slabU1, exit1);
                var active = new List<USeg>();
                for (int si = 0; si < occSegs.Count; ++si) {
                    USeg seg = occSegs[si];
                    if (seg.U0 > slabMid || seg.U1 < slabMid) continue;
                    double s0 = seg.Eval(slabU0);
                    double s1 = seg.Eval(slabU1);
                    if (s0 < entry0 - sEps && s1 < entry1 - sEps) continue;
                    if (s0 > exit0 + sEps && s1 > exit1 + sEps) continue;
                    active.Add(seg);
                }

                // Exact lower-envelope sweep across [slabU0, slabU1] handling arbitrary numbers of crossing occluders
                double curU = slabU0;
                while (curU < slabU1 - uEps) {
                    if (processedSlabs++ >= MaxProcessedSlabs) {
                        Error = $"Exceeded directional light-shaft slab work limit ({MaxProcessedSlabs}).";
                        return false;
                    }
                    if ((processedSlabs & 255) == 0 && Cancellation.IsCancellationRequested) {
                        Error = "Computation was cancelled.";
                        return false;
                    }

                    double xCur = exitLine.Eval(curU);
                    double uProbe = curU + Math.Min(uEps, 0.25 * (slabU1 - curU));

                    int winIdx = -1;
                    double winS = xCur;
                    double winProbe = exitLine.Eval(uProbe);
                    double winSlope = exitLine.Slope();

                    for (int ai = 0; ai < active.Count; ++ai) {
                        USeg seg = active[ai];
                        double sCur = seg.Eval(curU);
                        double sPrb = seg.Eval(uProbe);
                        double slope = seg.Slope();
                        if (sCur < winS - sEps ||
                            (Math.Abs(sCur - winS) <= sEps && (sPrb < winProbe - sEps || (Math.Abs(sPrb - winProbe) <= sEps && slope < winSlope)))) {
                            winIdx = ai;
                            winS = sCur;
                            winProbe = sPrb;
                            winSlope = slope;
                        }
                    }

                    double nextU = slabU1;
                    if (winIdx >= 0) {
                        USeg winSeg = active[winIdx];
                        if (TryIntersectU(winSeg, entryLine, out double uxEntry) && uxEntry > curU + uEps && uxEntry < nextU)
                            nextU = uxEntry;
                        if (TryIntersectU(winSeg, exitLine, out double uxExit) && uxExit > curU + uEps && uxExit < nextU)
                            nextU = uxExit;
                        for (int ai = 0; ai < active.Count; ++ai) {
                            if (ai == winIdx) continue;
                            if (TryIntersectU(winSeg, active[ai], out double ux) && ux > curU + uEps && ux < nextU)
                                nextU = ux;
                        }
                    } else {
                        for (int ai = 0; ai < active.Count; ++ai) {
                            if (TryIntersectU(exitLine, active[ai], out double ux) && ux > curU + uEps && ux < nextU)
                                nextU = ux;
                        }
                    }

                    double e0 = entryLine.Eval(curU);
                    double e1 = entryLine.Eval(nextU);
                    double x0 = exitLine.Eval(curU);
                    double x1 = exitLine.Eval(nextU);
                    double b0 = winIdx >= 0 ? Math.Min(x0, Math.Max(e0, active[winIdx].Eval(curU))) : x0;
                    double b1 = winIdx >= 0 ? Math.Min(x1, Math.Max(e1, active[winIdx].Eval(nextU))) : x1;

                    if (b0 - e0 > sEps || b1 - e1 > sEps) {
                        Vector2d p00 = origin + curU * perp + e0 * dir;
                        Vector2d p10 = origin + nextU * perp + e1 * dir;
                        Vector2d p11 = origin + nextU * perp + b1 * dir;
                        Vector2d p01 = origin + curU * perp + b0 * dir;

                        var poly = BuildCleanConvexPolygon(p00, p10, p11, p01, sEps);
                        if (poly != null && ScaledSignedAreaPositive(poly, origin)) {
                            double minAlong = Math.Min(e0, e1) - sMin;
                            double maxAlong = Math.Max(b0, b1) - sMin;
                            if (minAlong < 0.0) minAlong = 0.0;
                            if (maxAlong < minAlong) maxAlong = minAlong;
                            shafts.Add(new LightShaft2d(poly, minAlong, maxAlong, nextU - curU));
                        }
                    }

                    curU = nextU;
                }
            }

            lastDir = dir;
            lastPerp = perp;
            lastOrigin = origin;
            lastSMin = sMin;
            lastSpanS = sSpan;
            Shafts = shafts;
            Ok = true;
            return true;
        }

        /// <summary>
        /// Emits an XY-plane <see cref="DMesh3"/> (<c>z = 0</c>, <c>+Z</c> normals) of all computed light shafts with
        /// UVs <c>(across 0..1, alongNormalized 0..1)</c> and vertex colors <c>(fade, fade, fade)</c> where
        /// <c>fade = 1 - alongNormalized</c>. Uses the light frame cached from the most recent successful
        /// <see cref="Compute"/> call so later property edits do not corrupt attributes.
        /// Returns <c>null</c> when <see cref="Ok"/> is <c>false</c>.
        /// </summary>
        public DMesh3? ToShaftMesh2d()
        {
            if (!Ok || Shafts.Count == 0 || lastSpanS <= 0.0)
                return null;

            Vector2d dir = lastDir;
            Vector2d perp = lastPerp;
            Vector2d origin = lastOrigin;
            double sMin = lastSMin;

            var dm = new DMesh3();
            dm.EnableVertexNormals(new Vector3f(0f, 0f, 1f));
            dm.EnableVertexUVs(Vector2f.Zero);
            dm.EnableVertexColors(new Vector3f(1f, 1f, 1f));
            dm.EnableTriangleGroups(0);

            for (int si = 0; si < Shafts.Count; ++si) {
                Polygon2d poly = Shafts[si].Polygon;
                int vc = poly.VertexCount;
                if (vc < 3) continue;

                double u0 = double.PositiveInfinity, u1 = double.NegativeInfinity;
                for (int k = 0; k < vc; ++k) {
                    double u = (poly[k] - origin).Dot(perp);
                    if (u < u0) u0 = u;
                    if (u > u1) u1 = u;
                }
                double w = u1 - u0;

                var vids = new int[vc];
                for (int k = 0; k < vc; ++k) {
                    Vector2d p = poly[k];
                    double u = (p - origin).Dot(perp);
                    double s = (p - origin).Dot(dir);
                    double across = w > 0.0 ? (u - u0) / w : 0.0;
                    double along = (s - sMin) / lastSpanS;
                    if (along < 0.0) along = 0.0;
                    else if (along > 1.0) along = 1.0;
                    float fade = (float)(1.0 - along);

                    int vid = dm.AppendVertex(new Vector3d(p.x, p.y, 0.0));
                    dm.SetVertexNormal(vid, new Vector3f(0f, 0f, 1f));
                    dm.SetVertexUV(vid, new Vector2f((float)across, (float)along));
                    dm.SetVertexColor(vid, new Vector3f(fade, fade, fade));
                    vids[k] = vid;
                }

                for (int k = 1; k + 1 < vc; ++k) {
                    if (ExactPredicates.Orient2d(poly[0], poly[k], poly[k + 1]) > 0)
                        dm.AppendTriangle(vids[0], vids[k], vids[k + 1], si);
                }
            }

            return dm;
        }

        readonly struct USeg
        {
            public readonly double U0, S0, U1, S1;
            public USeg(double u0, double s0, double u1, double s1) { U0 = u0; S0 = s0; U1 = u1; S1 = s1; }
            public double Eval(double u)
            {
                double du = U1 - U0;
                if (du == 0.0) return Math.Min(S0, S1);
                return S0 + (S1 - S0) * ((u - U0) / du);
            }
            public double Slope()
            {
                double du = U1 - U0;
                return du == 0.0 ? 0.0 : (S1 - S0) / du;
            }
        }

        static bool AddUSeg(double ua, double sa, double ub, double sb, List<USeg> list, double uSpan)
        {
            if (ua > ub) {
                double tu = ua; ua = ub; ub = tu;
                double ts = sa; sa = sb; sb = ts;
            }
            if (!(ub - ua > 1e-13 * uSpan)) return false;
            list.Add(new USeg(ua, sa, ub, sb));
            return true;
        }

        static bool EvalBoxBounds(
            List<USeg> boxSegs, double u0, double u1, double uMid,
            out double entry0, out double entry1, out double exit0, out double exit1)
        {
            entry0 = double.PositiveInfinity;
            entry1 = double.PositiveInfinity;
            exit0 = double.NegativeInfinity;
            exit1 = double.NegativeInfinity;
            int hits = 0;

            for (int i = 0; i < boxSegs.Count; ++i) {
                USeg seg = boxSegs[i];
                if (seg.U0 > uMid || seg.U1 < uMid) continue;
                double s0 = seg.Eval(u0);
                double s1 = seg.Eval(u1);
                if (s0 < entry0) entry0 = s0;
                if (s1 < entry1) entry1 = s1;
                if (s0 > exit0) exit0 = s0;
                if (s1 > exit1) exit1 = s1;
                hits++;
            }
            return hits >= 2 && exit0 >= entry0 && exit1 >= entry1;
        }

        static bool TryIntersectU(USeg a, USeg b, out double ux)
        {
            ux = 0.0;
            double ma = a.Slope();
            double mb = b.Slope();
            double denom = ma - mb;
            if (denom == 0.0) return false;
            double uRef = Math.Max(a.U0, b.U0);
            double diff = b.Eval(uRef) - a.Eval(uRef);
            ux = uRef + diff / denom;
            return MathUtil.IsFinite(ux);
        }

        static Polygon2d? BuildCleanConvexPolygon(Vector2d p0, Vector2d p1, Vector2d p2, Vector2d p3, double eps)
        {
            var raw = new[] { p0, p1, p2, p3 };
            var pts = new List<Vector2d>(4);
            for (int i = 0; i < 4; ++i) {
                Vector2d p = raw[i];
                if (pts.Count == 0 || ScaledDist(p, pts[pts.Count - 1]) > eps)
                    pts.Add(p);
            }
            while (pts.Count > 1 && ScaledDist(pts[pts.Count - 1], pts[0]) <= eps)
                pts.RemoveAt(pts.Count - 1);
            if (pts.Count < 3) return null;
            return new Polygon2d(pts);
        }

        static bool ScaledSignedAreaPositive(Polygon2d poly, Vector2d origin)
        {
            int n = poly.VertexCount;
            if (n < 3) return false;
            double maxAbs = 0.0;
            for (int i = 0; i < n; ++i) {
                double dx = Math.Abs(poly[i].x - origin.x);
                double dy = Math.Abs(poly[i].y - origin.y);
                if (dx > maxAbs) maxAbs = dx;
                if (dy > maxAbs) maxAbs = dy;
            }
            if (maxAbs == 0.0) return false;
            int exp = BinaryExp(maxAbs);
            double ox = ExactPoint3.ScaleB(poly[0].x - origin.x, -exp);
            double oy = ExactPoint3.ScaleB(poly[0].y - origin.y, -exp);
            double sum = 0.0;
            for (int i = 1; i + 1 < n; ++i) {
                double ax = ExactPoint3.ScaleB(poly[i].x - origin.x, -exp) - ox;
                double ay = ExactPoint3.ScaleB(poly[i].y - origin.y, -exp) - oy;
                double bx = ExactPoint3.ScaleB(poly[i + 1].x - origin.x, -exp) - ox;
                double by = ExactPoint3.ScaleB(poly[i + 1].y - origin.y, -exp) - oy;
                sum += ax * by - ay * bx;
            }
            return sum > 0.0;
        }

        static double ScaledDist(Vector2d a, Vector2d b)
        {
            double dx = b.x - a.x;
            double dy = b.y - a.y;
            double maxAbs = Math.Max(Math.Abs(dx), Math.Abs(dy));
            if (maxAbs == 0.0) return 0.0;
            int exp = BinaryExp(maxAbs);
            double sx = ExactPoint3.ScaleB(dx, -exp);
            double sy = ExactPoint3.ScaleB(dy, -exp);
            return ExactPoint3.ScaleB(Math.Sqrt(sx * sx + sy * sy), exp);
        }

        static bool ClipSegmentToBox(Vector2d a, Vector2d b, AxisAlignedBox2d box, out Vector2d ca, out Vector2d cb)
        {
            double dx = b.x - a.x;
            double dy = b.y - a.y;
            double t0 = 0.0, t1 = 1.0;

            if (!ClipEdge(-dx, a.x - box.Min.x, ref t0, ref t1) ||
                !ClipEdge(dx, box.Max.x - a.x, ref t0, ref t1) ||
                !ClipEdge(-dy, a.y - box.Min.y, ref t0, ref t1) ||
                !ClipEdge(dy, box.Max.y - a.y, ref t0, ref t1)) {
                ca = Vector2d.Zero;
                cb = Vector2d.Zero;
                return false;
            }

            ca = new Vector2d(a.x + t0 * dx, a.y + t0 * dy);
            cb = new Vector2d(a.x + t1 * dx, a.y + t1 * dy);
            return MathUtil.IsFinite(ca.x) && MathUtil.IsFinite(ca.y) && MathUtil.IsFinite(cb.x) && MathUtil.IsFinite(cb.y);
        }

        static bool ClipEdge(double p, double q, ref double t0, ref double t1)
        {
            if (p == 0.0) return q >= 0.0;
            double r = q / p;
            if (p < 0.0) {
                if (r > t1) return false;
                if (r > t0) t0 = r;
            } else {
                if (r < t0) return false;
                if (r < t1) t1 = r;
            }
            return true;
        }

        static bool IsInsideAnyPolygon(Vector2d p, List<Vector2d[]> polys)
        {
            for (int pi = 0; pi < polys.Count; ++pi) {
                if (IsInsidePolygon(p, polys[pi]))
                    return true;
            }
            return false;
        }

        static bool IsInsidePolygon(Vector2d p, Vector2d[] ring)
        {
            bool inside = false;
            int n = ring.Length;
            for (int i = 0, j = n - 1; i < n; j = i++) {
                Vector2d a = ring[j], b = ring[i];
                if ((a.y > p.y) != (b.y > p.y)) {
                    int orient = a.y < b.y ? ExactPredicates.Orient2d(a, b, p) : ExactPredicates.Orient2d(b, a, p);
                    if (orient > 0) inside = !inside;
                }
            }
            return inside;
        }

        static Vector2d NormalizeScaled(Vector2d v)
        {
            double maxAbs = Math.Max(Math.Abs(v.x), Math.Abs(v.y));
            if (maxAbs == 0.0) return Vector2d.Zero;
            int exp = BinaryExp(maxAbs);
            double sx = ExactPoint3.ScaleB(v.x, -exp);
            double sy = ExactPoint3.ScaleB(v.y, -exp);
            double len = Math.Sqrt(sx * sx + sy * sy);
            return len > 0.0 ? new Vector2d(sx / len, sy / len) : Vector2d.Zero;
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
    }
}
