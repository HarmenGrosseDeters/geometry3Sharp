using System;
using System.Collections.Generic;
using System.Diagnostics.CodeAnalysis;

namespace g3
{
    /// <summary>
    /// Experimental: the enum may change. Outcome of <see cref="PlanarFacePolygons.Compute"/>.
    /// </summary>
    public enum PlanarFacePolygonsStatus
    {
        /// <summary><see cref="PlanarFacePolygons.Compute"/> has not run.</summary>
        NotComputed = 0,
        /// <summary>Polygons were extracted cleanly into <see cref="PlanarFacePolygons.Polygons"/>.</summary>
        Success = 1,
        /// <summary>Inputs are valid, but zero triangles matched the selection.</summary>
        Empty = 2,
        /// <summary>Mesh is null, plane/tangent is non-finite or degenerate, tolerance is invalid, or a triangle ID/vertex is invalid.</summary>
        InvalidInput = 3,
        /// <summary>One or more selected triangles deviate from the plane beyond <see cref="PlanarFacePolygons.PlaneTolerance"/>.</summary>
        NotPlanar = 4,
        /// <summary>Selected faces do not bound valid planar 2D loops (for example a closed 3D shell, degenerate loop, or invalid nesting).</summary>
        NonManifoldBoundary = 5
    }

    /// <summary>
    /// Experimental: the class may change. Extracts 2D polygons with holes (<see cref="GeneralPolygon2d"/>)
    /// from a planar subset of mesh triangles (such as the cut cap produced by <c>SolidPlaneCut</c> or
    /// <see cref="MeshPlaneCut"/>), projected into a double-precision plane frame (<see cref="PlaneFrame"/>).
    /// Each returned <see cref="GeneralPolygon2d"/> has a counter-clockwise outer ring and clockwise holes.
    /// Handles multiple disconnected islands and nested islands inside holes (returned as separate regions).
    /// Coordinates are centered at <see cref="PlaneOrigin"/> before projection to preserve precision at UTM/map scales.
    /// </summary>
    [Experimental("G3EXP004")]
    public class PlanarFacePolygons
    {
        /// <summary>Input mesh (not modified).</summary>
        public DMesh3 Mesh;

        /// <summary>Point on the target plane used as the 2D frame origin.</summary>
        public Vector3d PlaneOrigin;

        /// <summary>Plane normal (normalized during <see cref="Compute"/>). Defines <see cref="PlaneFrame"/> Z axis.</summary>
        public Vector3d PlaneNormal;

        /// <summary>
        /// Optional explicit 2D X axis in the plane. If zero or parallel to <see cref="PlaneNormal"/>,
        /// a deterministic right-handed orthonormal basis is constructed automatically.
        /// </summary>
        public Vector3d TangentU = Vector3d.Zero;

        /// <summary>Explicit list of triangle IDs to extract. Takes precedence over <see cref="TriangleGroupId"/> when non-null.</summary>
        public IReadOnlyList<int> TriangleIds;

        /// <summary>Triangle group ID to extract when <see cref="TriangleIds"/> is null (ignored if &lt; 0).</summary>
        public int TriangleGroupId = -1;

        /// <summary>When true (default), verify all selected triangle vertices lie within <see cref="PlaneTolerance"/> of the plane.</summary>
        public bool ValidatePlanarity = true;

        /// <summary>
        /// Maximum allowed distance from the plane when <see cref="ValidatePlanarity"/> is true.
        /// Negative (default) uses an automatic scale-relative tolerance of <c>1e-5</c> times the selected triangles' bounding diagonal.
        /// </summary>
        public double PlaneTolerance = -1.0;

        /// <summary>When true, remove collinear intermediate vertices along straight boundary edges (default false).</summary>
        public bool SimplifyCollinear = false;

        /// <summary>Outcome of the last <see cref="Compute"/> call.</summary>
        public PlanarFacePolygonsStatus Status { get; private set; }

        /// <summary>Human-readable reason on failure, or empty string on <see cref="PlanarFacePolygonsStatus.Success"/> / <see cref="PlanarFacePolygonsStatus.Empty"/>.</summary>
        public string Error { get; private set; } = "";

        /// <summary>Double-precision 3D frame (<c>Origin = PlaneOrigin</c>, <c>X = u</c>, <c>Y = v</c>, <c>Z = n</c>) used for projection.</summary>
        public Frame3d PlaneFrame { get; private set; } = Frame3d.Identity;

        /// <summary>Extracted 2D polygons with holes (CCW outer rings, CW holes), sorted deterministically by descending outer area.</summary>
        public List<GeneralPolygon2d> Polygons { get; private set; } = new List<GeneralPolygon2d>();

        /// <summary>Sum of areas across <see cref="Polygons"/>.</summary>
        public double TotalArea { get; private set; }

        /// <summary>Create an extractor for an explicit set of triangle IDs lying on the plane (<paramref name="planeOrigin"/>, <paramref name="planeNormal"/>).</summary>
        public PlanarFacePolygons(DMesh3 mesh, IEnumerable<int> triangleIds, Vector3d planeOrigin, Vector3d planeNormal)
        {
            Mesh = mesh;
            TriangleIds = triangleIds != null ? new List<int>(triangleIds) : null;
            TriangleGroupId = -1;
            PlaneOrigin = planeOrigin;
            PlaneNormal = planeNormal;
        }

        /// <summary>Create an extractor for all triangles in <paramref name="triangleGroupId"/> lying on the plane (<paramref name="planeOrigin"/>, <paramref name="planeNormal"/>).</summary>
        public PlanarFacePolygons(DMesh3 mesh, int triangleGroupId, Vector3d planeOrigin, Vector3d planeNormal)
        {
            Mesh = mesh;
            TriangleIds = null;
            TriangleGroupId = triangleGroupId;
            PlaneOrigin = planeOrigin;
            PlaneNormal = planeNormal;
        }

        /// <summary>
        /// Experimental: find all triangles of <paramref name="mesh"/> whose vertices lie within <paramref name="distanceTolerance"/>
        /// of the plane (<paramref name="planeOrigin"/>, <paramref name="planeNormal"/>) and whose triangle normal aligns with
        /// <paramref name="planeNormal"/> (<c>dot &gt;= minNormalAlignment</c>, or <c>|dot| &gt;= minNormalAlignment</c> when
        /// <paramref name="matchBothOrientations"/> is true). When <paramref name="distanceTolerance"/> &lt; 0, uses
        /// <c>1e-5</c> times the diagonal of the mesh's used-triangle bounding box.
        /// </summary>
        public static int[] FindPlanarTriangles(
            DMesh3 mesh,
            Vector3d planeOrigin,
            Vector3d planeNormal,
            double distanceTolerance = -1.0,
            double minNormalAlignment = 0.999,
            bool matchBothOrientations = false)
        {
            if (mesh == null || !planeOrigin.IsFinite || !planeNormal.IsFinite ||
                !MathUtil.IsFinite(distanceTolerance) || !MathUtil.IsFinite(minNormalAlignment))
                return Array.Empty<int>();
            if (!TrySafeNormalize(planeNormal, out Vector3d n))
                return Array.Empty<int>();

            AxisAlignedBox3d usedBounds = AxisAlignedBox3d.Empty;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(t.a), b = mesh.GetVertex(t.b), c = mesh.GetVertex(t.c);
                if (!a.IsFinite || !b.IsFinite || !c.IsFinite)
                    continue;
                usedBounds.Contain(a);
                usedBounds.Contain(b);
                usedBounds.Contain(c);
            }
            if (usedBounds.MaxDim < 0.0)
                return Array.Empty<int>();

            double tol = distanceTolerance >= 0.0 ? distanceTolerance : (1e-5 * usedBounds.DiagonalLength);
            var matched = new List<int>();
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(t.a), b = mesh.GetVertex(t.b), c = mesh.GetVertex(t.c);
                if (!a.IsFinite || !b.IsFinite || !c.IsFinite)
                    continue;
                if (Math.Abs((a - planeOrigin).Dot(n)) > tol ||
                    Math.Abs((b - planeOrigin).Dot(n)) > tol ||
                    Math.Abs((c - planeOrigin).Dot(n)) > tol)
                    continue;
                Vector3d cross = (b - a).Cross(c - a);
                if (!TrySafeNormalize(cross, out Vector3d tn))
                    continue;
                double align = tn.Dot(n);
                if (matchBothOrientations ? (Math.Abs(align) >= minNormalAlignment) : (align >= minNormalAlignment))
                    matched.Add(tid);
            }
            return matched.ToArray();
        }

        /// <summary>Extract 2D polygons with holes from the selected planar triangles and return <see cref="Status"/>.</summary>
        public PlanarFacePolygonsStatus Compute()
        {
            Status = PlanarFacePolygonsStatus.NotComputed;
            Error = "";
            PlaneFrame = Frame3d.Identity;
            Polygons = new List<GeneralPolygon2d>();
            TotalArea = 0.0;

            if (Mesh == null)
                return Fail(PlanarFacePolygonsStatus.InvalidInput, "Mesh must not be null.");
            if (!PlaneOrigin.IsFinite)
                return Fail(PlanarFacePolygonsStatus.InvalidInput, "PlaneOrigin must be finite.");
            if (!PlaneNormal.IsFinite || !TrySafeNormalize(PlaneNormal, out Vector3d n))
                return Fail(PlanarFacePolygonsStatus.InvalidInput, "PlaneNormal must be finite and non-zero.");
            if (!TangentU.IsFinite)
                return Fail(PlanarFacePolygonsStatus.InvalidInput, "TangentU must be finite.");
            if (!MathUtil.IsFinite(PlaneTolerance))
                return Fail(PlanarFacePolygonsStatus.InvalidInput, "PlaneTolerance must be finite.");

            BuildPlaneBasis(n, TangentU, out Vector3d u, out Vector3d vAxis);
            PlaneFrame = new Frame3d(PlaneOrigin, u, vAxis, n);

            // Gather unique valid triangle IDs deterministically.
            int maxTid = Mesh.MaxTriangleID;
            bool[] inSet = new bool[maxTid];
            var selected = new List<int>();

            if (TriangleIds != null) {
                for (int i = 0; i < TriangleIds.Count; ++i) {
                    int tid = TriangleIds[i];
                    if (tid < 0 || tid >= maxTid || !Mesh.IsTriangle(tid))
                        return Fail(PlanarFacePolygonsStatus.InvalidInput, "TriangleIds contains an invalid triangle ID: " + tid);
                    if (!inSet[tid]) {
                        inSet[tid] = true;
                        selected.Add(tid);
                    }
                }
            } else if (TriangleGroupId >= 0) {
                if (!Mesh.HasTriangleGroups) {
                    Status = PlanarFacePolygonsStatus.Empty;
                    return Status;
                }
                foreach (int tid in Mesh.TriangleIndices()) {
                    if (Mesh.GetTriangleGroup(tid) == TriangleGroupId) {
                        inSet[tid] = true;
                        selected.Add(tid);
                    }
                }
            } else {
                Status = PlanarFacePolygonsStatus.Empty;
                return Status;
            }

            if (selected.Count == 0) {
                Status = PlanarFacePolygonsStatus.Empty;
                return Status;
            }
            selected.Sort();

            // Validate vertex finiteness and compute bounding diagonal of selected triangles only.
            AxisAlignedBox3d subsetBounds = AxisAlignedBox3d.Empty;
            for (int i = 0; i < selected.Count; ++i) {
                Index3i tri = Mesh.GetTriangle(selected[i]);
                Vector3d a = Mesh.GetVertex(tri.a), b = Mesh.GetVertex(tri.b), c = Mesh.GetVertex(tri.c);
                if (!a.IsFinite || !b.IsFinite || !c.IsFinite)
                    return Fail(PlanarFacePolygonsStatus.InvalidInput, "Selected triangles contain a non-finite vertex.");
                subsetBounds.Contain(a);
                subsetBounds.Contain(b);
                subsetBounds.Contain(c);
            }

            if (ValidatePlanarity) {
                double tol = PlaneTolerance >= 0.0 ? PlaneTolerance : (1e-5 * subsetBounds.DiagonalLength);
                for (int i = 0; i < selected.Count; ++i) {
                    Index3i tri = Mesh.GetTriangle(selected[i]);
                    for (int k = 0; k < 3; ++k) {
                        Vector3d p = Mesh.GetVertex(tri[k]);
                        double dist = Math.Abs((p - PlaneOrigin).Dot(n));
                        if (dist > tol)
                            return Fail(PlanarFacePolygonsStatus.NotPlanar,
                                "Selected triangle vertex deviates from plane by " + dist + " (tolerance " + tol + ").");
                    }
                }
            }

            // Partition selected triangles into edge-connected components (deterministic BFS from sorted IDs).
            bool[] visited = new bool[maxTid];
            var queue = new Queue<int>();
            var components = new List<int[]>();
            var compList = new List<int>();

            for (int i = 0; i < selected.Count; ++i) {
                int seed = selected[i];
                if (visited[seed])
                    continue;
                compList.Clear();
                visited[seed] = true;
                queue.Enqueue(seed);
                while (queue.Count > 0) {
                    int cur = queue.Dequeue();
                    compList.Add(cur);
                    Index3i nbrs = Mesh.GetTriNeighbourTris(cur);
                    for (int j = 0; j < 3; ++j) {
                        int nb = nbrs[j];
                        if (nb != DMesh3.InvalidID && inSet[nb] && !visited[nb]) {
                            visited[nb] = true;
                            queue.Enqueue(nb);
                        }
                    }
                }
                compList.Sort();
                components.Add(compList.ToArray());
            }

            // Extract boundary loops for all edge-connected components first and count how many rings use each vertex.
            // Any vertex used more than once across the extracted rings is pinned during collinear simplification
            // so touching rings keep their shared vertex and cannot cross after rounding.
            var componentLoops = new List<MeshRegionBoundaryLoops>(components.Count);
            var vertexUseCount = new Dictionary<int, int>();
            for (int ci = 0; ci < components.Count; ++ci) {
                int[] compTris = components[ci];
                MeshRegionBoundaryLoops bLoops;
                try {
                    bLoops = new MeshRegionBoundaryLoops(Mesh, compTris, true);
                } catch (Exception ex) {
                    return Fail(PlanarFacePolygonsStatus.NonManifoldBoundary, "Failed to extract region boundary loops: " + ex.Message);
                }
                if (bLoops.Loops == null || bLoops.Loops.Count == 0)
                    return Fail(PlanarFacePolygonsStatus.NonManifoldBoundary, "Selected planar component has no boundary loops (closed shell or degenerate topology).");

                for (int li = 0; li < bLoops.Loops.Count; ++li) {
                    EdgeLoop loop = bLoops.Loops[li];
                    if (loop == null || loop.Vertices == null || loop.Vertices.Length < 3)
                        return Fail(PlanarFacePolygonsStatus.NonManifoldBoundary, "Boundary loop has fewer than 3 vertices.");
                    for (int vi = 0; vi < loop.Vertices.Length; ++vi) {
                        int vid = loop.Vertices[vi];
                        vertexUseCount.TryGetValue(vid, out int count);
                        vertexUseCount[vid] = count + 1;
                    }
                }
                componentLoops.Add(bLoops);
            }

            // Project each component's boundary loops and assemble CCW outer + CW holes.
            var extracted = new List<GeneralPolygon2d>(components.Count);
            for (int ci = 0; ci < componentLoops.Count; ++ci) {
                MeshRegionBoundaryLoops bLoops = componentLoops[ci];

                var projected = new List<Polygon2d>(bLoops.Loops.Count);
                for (int li = 0; li < bLoops.Loops.Count; ++li) {
                    EdgeLoop loop = bLoops.Loops[li];

                    var pts = new List<Vector2d>(loop.Vertices.Length);
                    bool[] pinned = SimplifyCollinear ? new bool[loop.Vertices.Length] : null;
                    for (int vi = 0; vi < loop.Vertices.Length; ++vi) {
                        int vid = loop.Vertices[vi];
                        Vector3d d = Mesh.GetVertex(vid) - PlaneOrigin;
                        pts.Add(new Vector2d(d.Dot(u), d.Dot(vAxis)));
                        if (pinned != null && vertexUseCount[vid] > 1)
                            pinned[vi] = true;
                    }

                    if (SimplifyCollinear)
                        pts = RemoveCollinearVertices(pts, pinned);

                    if (pts.Count < 3)
                        return Fail(PlanarFacePolygonsStatus.NonManifoldBoundary, "Boundary loop collapsed to fewer than 3 vertices.");

                    var poly = new Polygon2d(pts);
                    double absArea = Math.Abs(poly.SignedArea);
                    if (!(absArea > 0.0) || !MathUtil.IsFinite(absArea))
                        return Fail(PlanarFacePolygonsStatus.NonManifoldBoundary, "Boundary loop has zero or non-finite area.");

                    projected.Add(poly);
                }

                // In a connected planar 2-manifold region, the loop with largest |SignedArea| is the outer ring.
                int outerIdx = 0;
                double maxArea = Math.Abs(projected[0].SignedArea);
                for (int li = 1; li < projected.Count; ++li) {
                    double a = Math.Abs(projected[li].SignedArea);
                    if (a > maxArea) {
                        maxArea = a;
                        outerIdx = li;
                    }
                }

                Polygon2d outer = projected[outerIdx];
                if (outer.IsClockwise)
                    outer.Reverse();

                var holes = new List<Polygon2d>();
                for (int li = 0; li < projected.Count; ++li) {
                    if (li == outerIdx)
                        continue;
                    Polygon2d hole = projected[li];
                    if (!hole.IsClockwise)
                        hole.Reverse();

                    // Verify every hole lies within the outer boundary (allowing single-vertex boundary touches).
                    if (!IsHoleInsideOuter(outer, hole))
                        return Fail(PlanarFacePolygonsStatus.NonManifoldBoundary, "Extracted inner boundary loop is not contained within the outer boundary.");

                    holes.Add(hole);
                }

                holes.Sort(CompareLoopsDescendingAbsArea);
                var gp = new GeneralPolygon2d(outer);
                for (int hi = 0; hi < holes.Count; ++hi)
                    gp.AddHole(holes[hi], bCheckContainment: false, bCheckOrientation: true);

                if (!(gp.Area > 0.0) || !MathUtil.IsFinite(gp.Area))
                    return Fail(PlanarFacePolygonsStatus.NonManifoldBoundary, "Extracted polygon has non-positive net area.");

                extracted.Add(gp);
            }

            extracted.Sort(CompareGeneralPolygons);
            double total = 0.0;
            for (int i = 0; i < extracted.Count; ++i)
                total += extracted[i].Area;

            Polygons = extracted;
            TotalArea = total;
            Status = PlanarFacePolygonsStatus.Success;
            Error = "";
            return Status;
        }

        PlanarFacePolygonsStatus Fail(PlanarFacePolygonsStatus status, string message)
        {
            Status = status;
            Error = message;
            Polygons = new List<GeneralPolygon2d>();
            TotalArea = 0.0;
            return status;
        }

        static List<Vector2d> RemoveCollinearVertices(List<Vector2d> pts, bool[] pinned)
        {
            // First drop exact consecutive duplicates, preserving pinned status if either duplicate is pinned.
            var cur = new List<Vector2d>(pts.Count);
            var curPinned = new List<bool>(pts.Count);
            for (int i = 0; i < pts.Count; ++i) {
                Vector2d p = pts[i];
                bool pin = pinned != null && pinned[i];
                if (cur.Count == 0 || cur[cur.Count - 1] != p) {
                    cur.Add(p);
                    curPinned.Add(pin);
                } else if (pin) {
                    curPinned[curPinned.Count - 1] = true;
                }
            }
            while (cur.Count > 1 && cur[cur.Count - 1] == cur[0]) {
                if (curPinned[curPinned.Count - 1])
                    curPinned[0] = true;
                cur.RemoveAt(cur.Count - 1);
                curPinned.RemoveAt(curPinned.Count - 1);
            }

            bool changed = true;
            while (changed && cur.Count > 3) {
                changed = false;
                var next = new List<Vector2d>(cur.Count);
                var nextPinned = new List<bool>(cur.Count);
                int n = cur.Count;
                for (int i = 0; i < n; ++i) {
                    Vector2d prev = cur[(i + n - 1) % n];
                    Vector2d mid = cur[i];
                    Vector2d fwd = cur[(i + 1) % n];
                    bool pin = curPinned[i];
                    if (!pin) {
                        Vector2d e1 = mid - prev;
                        Vector2d e2 = fwd - mid;
                        double l1Sq = e1.LengthSquared;
                        double l2Sq = e2.LengthSquared;
                        if (l1Sq == 0.0 || l2Sq == 0.0) {
                            changed = true;
                            continue;
                        }
                        double cross = e1.x * e2.y - e1.y * e2.x;
                        double dot = e1.x * e2.x + e1.y * e2.y;
                        // Collinear forward continuation: sin(theta)^2 <= 1e-18 (sin(theta) <= 1e-9), scale-free.
                        if (dot > 0.0 && (cross * cross) <= 1e-18 * l1Sq * l2Sq && (next.Count + (n - i - 1)) >= 3) {
                            changed = true;
                            continue;
                        }
                    }
                    next.Add(mid);
                    nextPinned.Add(pin);
                }
                cur = next;
                curPinned = nextPinned;
            }
            return cur;
        }

        static bool IsHoleInsideOuter(Polygon2d outer, Polygon2d hole)
        {
            // Quick AABB rejection (with tiny relative slack for numerical touches)
            AxisAlignedBox2d ob = outer.GetBounds();
            AxisAlignedBox2d hb = hole.GetBounds();
            double slack = 1e-9 * Math.Max(ob.MaxDim, 1e-30);
            if (hb.Min.x < ob.Min.x - slack || hb.Max.x > ob.Max.x + slack ||
                hb.Min.y < ob.Min.y - slack || hb.Max.y > ob.Max.y + slack)
                return false;

            // Check a point strictly inside or on hole: first try edge midpoints & vertices that are not outer vertices.
            int hn = hole.VertexCount;
            for (int i = 0; i < hn; ++i) {
                Vector2d mid = 0.5 * (hole[i] + hole[(i + 1) % hn]);
                int cls = PointInPolygonExact(outer, mid);
                if (cls > 0)
                    return true;
                if (cls < 0)
                    return false;
            }
            // Fallback: test vertices directly.
            for (int i = 0; i < hn; ++i) {
                int cls = PointInPolygonExact(outer, hole[i]);
                if (cls > 0)
                    return true;
                if (cls < 0)
                    return false;
            }
            // All vertices/midpoints lie on boundary edges of outer (degenerately coincident).
            return Math.Abs(hole.SignedArea) < Math.Abs(outer.SignedArea);
        }

        // Returns +1 if strictly inside CCW polygon, 0 if on an edge/vertex, -1 if strictly outside (exact Orient2d winding number).
        static int PointInPolygonExact(Polygon2d poly, Vector2d p)
        {
            int winding = 0;
            int n = poly.VertexCount;
            for (int i = 0; i < n; ++i) {
                Vector2d a = poly[i];
                Vector2d b = poly[(i + 1) % n];

                int orient = ExactPredicates.Orient2d(a, b, p);
                if (orient == 0 && OnSegmentBoundingBox(a, b, p))
                    return 0;

                if (a.y <= p.y) {
                    if (b.y > p.y && orient > 0)
                        winding++;
                } else {
                    if (b.y <= p.y && orient < 0)
                        winding--;
                }
            }
            return winding != 0 ? 1 : -1;
        }

        static bool OnSegmentBoundingBox(Vector2d a, Vector2d b, Vector2d p)
        {
            return p.x >= Math.Min(a.x, b.x) && p.x <= Math.Max(a.x, b.x) &&
                   p.y >= Math.Min(a.y, b.y) && p.y <= Math.Max(a.y, b.y);
        }

        static int CompareLoopsDescendingAbsArea(Polygon2d a, Polygon2d b)
        {
            int c = Math.Abs(b.SignedArea).CompareTo(Math.Abs(a.SignedArea));
            if (c != 0)
                return c;
            return CompareLexMinVertex(a, b);
        }

        static int CompareGeneralPolygons(GeneralPolygon2d a, GeneralPolygon2d b)
        {
            int c = Math.Abs(b.Outer.SignedArea).CompareTo(Math.Abs(a.Outer.SignedArea));
            if (c != 0)
                return c;
            return CompareLexMinVertex(a.Outer, b.Outer);
        }

        static int CompareLexMinVertex(Polygon2d a, Polygon2d b)
        {
            Vector2d ma = LexMinVertex(a), mb = LexMinVertex(b);
            int cx = ma.x.CompareTo(mb.x);
            if (cx != 0) return cx;
            return ma.y.CompareTo(mb.y);
        }

        static Vector2d LexMinVertex(Polygon2d poly)
        {
            Vector2d best = poly[0];
            for (int i = 1; i < poly.VertexCount; ++i) {
                Vector2d v = poly[i];
                if (v.x < best.x || (v.x == best.x && v.y < best.y))
                    best = v;
            }
            return best;
        }

        static void BuildPlaneBasis(Vector3d n, Vector3d tangentU, out Vector3d u, out Vector3d vAxis)
        {
            if (TrySafeNormalize(tangentU, out Vector3d tUnit)) {
                Vector3d proj = tUnit - tUnit.Dot(n) * n;
                if (proj.LengthSquared > 1e-24 && TrySafeNormalize(proj, out u)) {
                    vAxis = n.Cross(u);
                    if (TrySafeNormalize(vAxis, out vAxis))
                        return;
                }
            }

            Vector3d pick = (Math.Abs(n.x) < 0.9) ? Vector3d.AxisX : Vector3d.AxisY;
            Vector3d ortho = pick - pick.Dot(n) * n;
            TrySafeNormalize(ortho, out u);
            vAxis = n.Cross(u);
            TrySafeNormalize(vAxis, out vAxis);
        }

        static bool TrySafeNormalize(Vector3d vec, out Vector3d unit)
        {
            double maxC = Math.Max(Math.Abs(vec.x), Math.Max(Math.Abs(vec.y), Math.Abs(vec.z)));
            if (maxC == 0.0 || !MathUtil.IsFinite(maxC)) {
                unit = Vector3d.Zero;
                return false;
            }
            if (vec.LengthSquared == 1.0) {
                unit = vec;
                return true;
            }
            long bits = BitConverter.DoubleToInt64Bits(maxC);
            int biased = (int)((bits >> 52) & 0x7FFL);
            int exp;
            if (biased == 0) {
                double norm = maxC * 18014398509481984.0;
                exp = (int)((BitConverter.DoubleToInt64Bits(norm) >> 52) & 0x7FFL) - 1023 - 54;
            } else {
                exp = biased - 1023;
            }
            Vector3d scaled = new Vector3d(
                ScaleByPow2(vec.x, -exp),
                ScaleByPow2(vec.y, -exp),
                ScaleByPow2(vec.z, -exp));
            unit = scaled / scaled.Length;
            return true;
        }

        static double ScaleByPow2(double v, int exp)
        {
            if (v == 0.0 || exp == 0)
                return v;
            while (exp > 1023) {
                v *= BitConverter.Int64BitsToDouble((long)(1023 + 1023) << 52);
                exp -= 1023;
            }
            while (exp < -1022) {
                v *= BitConverter.Int64BitsToDouble((long)(-1022 + 1023) << 52);
                exp += 1022;
            }
            return v * BitConverter.Int64BitsToDouble((long)(exp + 1023) << 52);
        }
    }
}
