using System;
using System.Collections.Generic;
using System.Numerics;
using g3;

namespace gs
{
    /// <summary>Overall outcome of <see cref="PathSection.Compute"/>.</summary>
    public enum PathSectionStatus
    {
        /// <summary>Global inputs are valid and every mesh completed with <see cref="MeshPathSectionStatus.Ok"/> or <see cref="MeshPathSectionStatus.NoIntersection"/>.</summary>
        Ok = 0,
        /// <summary>Global inputs are valid and all meshes were processed into <see cref="PathSection.Results"/>, but at least one mesh failed validation (empty, null, or non-finite).</summary>
        PartialFailure = 1,
        /// <summary>Global inputs are invalid (null or empty <see cref="PathSection.Meshes"/>, <see cref="PathSection.Path"/> with fewer than 2 points, a zero-length path segment, or an undefined <see cref="PathSection.UpAxis"/>).</summary>
        InvalidInput = 2,
        /// <summary>A <see cref="PathSection.Path"/> vertex has a NaN or infinite coordinate, or cumulative path station overflows finite double.</summary>
        NonFiniteCoordinate = 3,
        /// <summary>Operation was cancelled via <see cref="PathSection.CancelF"/>.</summary>
        Cancelled = 4
    }

    /// <summary>Outcome for a single input mesh in <see cref="PathSection.Results"/>.</summary>
    public enum MeshPathSectionStatus
    {
        /// <summary>Mesh was sectioned and had at least one intersection with the vertical curtain.</summary>
        Ok = 0,
        /// <summary>Mesh is valid (non-empty, finite referenced vertices) but does not intersect the curtain; <see cref="MeshPathSectionResult.Gaps"/> contains [0, TotalLength].</summary>
        NoIntersection = 1,
        /// <summary>Mesh entry is null or contains zero triangles.</summary>
        EmptyOrNullMesh = 2,
        /// <summary>A vertex referenced by a triangle in this mesh has a NaN or infinite coordinate.</summary>
        NonFiniteCoordinate = 3,
        /// <summary>Operation was cancelled before this mesh completed.</summary>
        Cancelled = 4
    }

    /// <summary>Exact geometric classification of a triangle-curtain intersection record.</summary>
    public enum PathSectionSegmentKind
    {
        /// <summary>Non-vertical 1D crossing through the interior of the triangle (exact t0 &lt; t1).</summary>
        Crossing = 0,
        /// <summary>Vertical 1D crossing of a vertical triangle at a single station (exact t0 == t1, h0 &lt; h1).</summary>
        VerticalCrossing = 1,
        /// <summary>1D segment from a triangle edge lying in the curtain plane (2 vertices on plane, 1 strictly off).</summary>
        EdgeInCurtain = 2,
        /// <summary>1D boundary segment of a whole triangle lying in the curtain plane (all 3 vertices on plane: 3, 4, or 5 boundary segments for a positive-area clipped polygon, or 1 segment for a collinear or boundary-edge intersection).</summary>
        TriangleInCurtain = 3,
        /// <summary>0D point contact where exactly one triangle vertex lies in the curtain plane and the other two lie strictly on the same side.</summary>
        VertexInCurtain = 4,
        /// <summary>0D point contact arising from clipping a crossing, in-curtain edge, or coplanar triangle to a panel endpoint (t = 0 or t = 1), or from a zero-size degenerate triangle.</summary>
        PointTouch = 5
    }

    /// <summary>
    /// One section segment (or 0D contact) in station-height coordinates produced by intersecting a single
    /// source triangle with one vertical curtain panel of <see cref="PathSection.Path"/>.
    /// </summary>
    public struct PathSectionSegment
    {
        /// <summary>Zero-based index of the path segment <c>Path[k] -&gt; Path[k + 1]</c> that produced this record.</summary>
        public int PathSegmentIndex;
        /// <summary>Source triangle ID in the input <see cref="DMesh3"/>.</summary>
        public int TriangleId;
        /// <summary>Exact geometric classification of this triangle-curtain intersection.</summary>
        public PathSectionSegmentKind Kind;
        /// <summary>Start station along <see cref="PathSection.Path"/> (cumulative plan length).</summary>
        public double StartStation;
        /// <summary>Elevation along <see cref="PathSection.UpAxis"/> at <see cref="StartStation"/>.</summary>
        public double StartHeight;
        /// <summary>End station along <see cref="PathSection.Path"/> (always greater than or equal to <see cref="StartStation"/>).</summary>
        public double EndStation;
        /// <summary>Elevation along <see cref="PathSection.UpAxis"/> at <see cref="EndStation"/>.</summary>
        public double EndHeight;

        /// <summary>Creates a section segment record in station-height coordinates.</summary>
        public PathSectionSegment(
            int pathSegmentIndex, int triangleId, PathSectionSegmentKind kind,
            double startStation, double startHeight, double endStation, double endHeight)
        {
            PathSegmentIndex = pathSegmentIndex;
            TriangleId = triangleId;
            Kind = kind;
            StartStation = startStation;
            StartHeight = startHeight;
            EndStation = endStation;
            EndHeight = endHeight;
        }

        /// <summary>True when <see cref="Kind"/> is a 0D point contact (<see cref="PathSectionSegmentKind.VertexInCurtain"/> or <see cref="PathSectionSegmentKind.PointTouch"/>).</summary>
        public bool IsPointContact
        {
            get { return Kind == PathSectionSegmentKind.VertexInCurtain || Kind == PathSectionSegmentKind.PointTouch; }
        }
    }

    /// <summary>Station range along <see cref="PathSection.Path"/> where a mesh has no intersection with the vertical curtain.</summary>
    public struct PathSectionGap
    {
        /// <summary>Start station of the uncovered interval.</summary>
        public double StartStation;
        /// <summary>End station of the uncovered interval.</summary>
        public double EndStation;

        /// <summary>Creates an uncovered station interval.</summary>
        public PathSectionGap(double startStation, double endStation)
        {
            StartStation = startStation;
            EndStation = endStation;
        }
    }

    /// <summary>Section result for one input mesh, in canonical path order.</summary>
    public sealed class MeshPathSectionResult
    {
        /// <summary>Zero-based index of this mesh in <see cref="PathSection.Meshes"/>.</summary>
        public int MeshIndex { get; }
        /// <summary>Outcome status for this mesh.</summary>
        public MeshPathSectionStatus Status { get; }
        /// <summary>Diagnostic message when <see cref="Status"/> is an error; empty otherwise.</summary>
        public string Message { get; }
        /// <summary>Ordered section segments and contacts in canonical path order.</summary>
        public IReadOnlyList<PathSectionSegment> Segments { get; }
        /// <summary>Ordered uncovered station intervals along the path where this mesh does not meet the curtain.</summary>
        public IReadOnlyList<PathSectionGap> Gaps { get; }

        internal MeshPathSectionResult(
            int meshIndex,
            MeshPathSectionStatus status,
            string message,
            IReadOnlyList<PathSectionSegment> segments,
            IReadOnlyList<PathSectionGap> gaps)
        {
            MeshIndex = meshIndex;
            Status = status;
            Message = message ?? "";
            Segments = segments;
            Gaps = gaps;
        }
    }

    /// <summary>
    /// Cuts one or more triangle meshes (terrain, closed solids, open sheets) with the vertical curtain
    /// formed by a 2D polyline path, returning ordered (station, height) segments with source triangle IDs,
    /// uncovered gaps, and per-mesh statuses without omitting any contact silently.
    /// <para>
    /// All side-of-curtain classifications use exact <see cref="ExactPredicates.Orient2d"/> and exact rational
    /// clipping/ordering, with <see cref="DMeshAABBTree3"/> spatial acceleration cached per unchanged mesh.
    /// </para>
    /// <para>
    /// Records of one mesh that meet in one point (exactly the same station and height), also across a bend of
    /// <see cref="Path"/>, carry bit-identical numbers, so outlines can be chained by equality.
    /// </para>
    /// <para>
    /// Experimental API: additive surface introduced for multi-mesh path sections; details may adjust before stabilisation.
    /// </para>
    /// </summary>
    public class PathSection
    {
        /// <summary>Input triangle meshes to cut with the vertical curtain (terrain, closed solids, or open sheets).</summary>
        public IReadOnlyList<DMesh3> Meshes;
        /// <summary>
        /// 2D polyline forming the vertical curtain in plan coordinates of <see cref="UpAxis"/>:
        /// (x, y) for <see cref="TerrainUpAxis.Z"/>, (z, x) for <see cref="TerrainUpAxis.Y"/>,
        /// (y, z) for <see cref="TerrainUpAxis.X"/>. Must contain at least 2 points with no zero-length segments.
        /// </summary>
        public IReadOnlyList<Vector2d> Path;
        /// <summary>Axis along which elevation is read (default <see cref="TerrainUpAxis.Z"/>).</summary>
        public TerrainUpAxis UpAxis = TerrainUpAxis.Z;
        /// <summary>Polled during <see cref="Compute"/>; returning true cancels the run.</summary>
        public Func<bool> CancelF = () => false;

        /// <summary>Overall status of the last <see cref="Compute"/> call.</summary>
        public PathSectionStatus Status { get; private set; }
        /// <summary>Diagnostic message when <see cref="Status"/> is not <see cref="PathSectionStatus.Ok"/>; empty on success.</summary>
        public string Message { get; private set; } = "";
        /// <summary>Total plan length of <see cref="Path"/> (0 on global failure).</summary>
        public double TotalLength { get; private set; }
        /// <summary>Per-mesh section results, aligned 1-to-1 with <see cref="Meshes"/> (empty on global failure).</summary>
        public IReadOnlyList<MeshPathSectionResult> Results { get; private set; } = EmptyResults;

        static readonly IReadOnlyList<MeshPathSectionResult> EmptyResults = Array.AsReadOnly(new MeshPathSectionResult[0]);
        static readonly IReadOnlyList<PathSectionSegment> EmptySegments = Array.AsReadOnly(new PathSectionSegment[0]);
        static readonly IReadOnlyList<PathSectionGap> EmptyGaps = Array.AsReadOnly(new PathSectionGap[0]);

        const double EpsUnit = 1.1102230246251565e-16; // 2^-53
        const double MinNormal = 2.2250738585072014e-308;

        // Internal work counters for complexity and fast-path tests (reset on every Compute).
        internal long LastCandidateTriangles { get; private set; }
        internal long LastExactOrientFallbacks { get; private set; }

        /// <summary>Creates an unconfigured <see cref="PathSection"/> instance.</summary>
        public PathSection() { }

        /// <summary>Creates a <see cref="PathSection"/> targeting the given meshes.</summary>
        public PathSection(IReadOnlyList<DMesh3> meshes)
        {
            Meshes = meshes;
        }

        /// <summary>Creates a <see cref="PathSection"/> targeting the given meshes and polyline path.</summary>
        public PathSection(IReadOnlyList<DMesh3> meshes, IReadOnlyList<Vector2d> path)
        {
            Meshes = meshes;
            Path = path;
        }

        /// <summary>
        /// Cuts all meshes in <see cref="Meshes"/> against the vertical curtain of <see cref="Path"/>.
        /// Returns true on <see cref="PathSectionStatus.Ok"/>; returns false on global failure, cancellation,
        /// or <see cref="PathSectionStatus.PartialFailure"/> (in which case valid meshes are still populated in <see cref="Results"/>).
        /// </summary>
        public bool Compute()
        {
            Results = EmptyResults;
            TotalLength = 0.0;
            Status = PathSectionStatus.Ok;
            Message = "";
            LastCandidateTriangles = 0;
            LastExactOrientFallbacks = 0;

            Func<bool> cancel = CancelF ?? (() => false);
            if (cancel()) return FailGlobal(PathSectionStatus.Cancelled, "cancelled");

            if (!Enum.IsDefined(typeof(TerrainUpAxis), UpAxis))
                return FailGlobal(PathSectionStatus.InvalidInput, "undefined UpAxis");
            if (Meshes == null || Meshes.Count == 0)
                return FailGlobal(PathSectionStatus.InvalidInput, "Meshes must contain at least one entry");
            if (Path == null || Path.Count < 2)
                return FailGlobal(PathSectionStatus.InvalidInput, "Path must contain at least 2 points");

            int pathCount = Path.Count;
            int segCount = pathCount - 1;
            var pathPts = new Vector2d[pathCount];
            for (int i = 0; i < pathCount; ++i) {
                Vector2d pt = Path[i];
                if (!TerrainContours.IsFinite(pt.x) || !TerrainContours.IsFinite(pt.y))
                    return FailGlobal(PathSectionStatus.NonFiniteCoordinate, "Path point " + i + " has a non-finite coordinate");
                pathPts[i] = pt;
            }

            var segStarts = new double[segCount];
            var segLens = new double[segCount];
            var segEnds = new double[segCount];
            double cumStation = 0.0;
            for (int k = 0; k < segCount; ++k) {
                Vector2d A = pathPts[k];
                Vector2d B = pathPts[k + 1];
                if (A.x == B.x && A.y == B.y)
                    return FailGlobal(PathSectionStatus.InvalidInput, "Path segment " + k + " has zero length (duplicate consecutive vertices)");
                double len = TerrainProfile.SegmentLength(A, B);
                double end = cumStation + len;
                if (!TerrainContours.IsFinite(len) || !TerrainContours.IsFinite(end))
                    return FailGlobal(PathSectionStatus.NonFiniteCoordinate, "cumulative path station overflows finite double");
                segStarts[k] = cumStation;
                segLens[k] = len;
                segEnds[k] = end;
                cumStation = end;
            }

            if (cancel()) return FailGlobal(PathSectionStatus.Cancelled, "cancelled");

            int meshCount = Meshes.Count;
            var results = new MeshPathSectionResult[meshCount];
            var nextCache = new Dictionary<DMesh3, PreparedMesh>(meshCount);
            bool anyMeshError = false;
            string firstError = "";

            var candidates = new List<int>();
            var panelRecords = new List<PendingSegment>();
            var interiorGaps = new List<Index2i>();
            long candidateTotal = 0;
            long exactFallbacks = 0;

            for (int mi = 0; mi < meshCount; ++mi) {
                if (cancel()) {
                    preparedCache = nextCache;
                    return FailGlobal(PathSectionStatus.Cancelled, "cancelled");
                }

                DMesh3 mesh = Meshes[mi];
                if (mesh == null) {
                    anyMeshError = true;
                    string msg = "mesh " + mi + " is null";
                    if (firstError.Length == 0) firstError = msg;
                    results[mi] = new MeshPathSectionResult(mi, MeshPathSectionStatus.EmptyOrNullMesh, msg, EmptySegments, EmptyGaps);
                    continue;
                }
                if (mesh.TriangleCount == 0) {
                    anyMeshError = true;
                    string msg = "mesh " + mi + " has no triangles";
                    if (firstError.Length == 0) firstError = msg;
                    results[mi] = new MeshPathSectionResult(mi, MeshPathSectionStatus.EmptyOrNullMesh, msg, EmptySegments, EmptyGaps);
                    continue;
                }

                PreparedMesh prep;
                if (!TryGetOrPrepare(mesh, cancel, nextCache, out prep)) {
                    preparedCache = nextCache;
                    return FailGlobal(PathSectionStatus.Cancelled, "cancelled");
                }

                if (prep.HasNonFinite) {
                    anyMeshError = true;
                    string msg = "mesh " + mi + " vertex " + prep.NonFiniteVertexId + " has a non-finite coordinate";
                    if (firstError.Length == 0) firstError = msg;
                    results[mi] = new MeshPathSectionResult(mi, MeshPathSectionStatus.NonFiniteCoordinate, msg, EmptySegments, EmptyGaps);
                    continue;
                }

                var allSegments = new List<PathSectionSegment>();
                var allGaps = new List<PathSectionGap>();
                bool prevEndCovered = true;

                AxisAlignedBox3d rootBox = prep.Tree.Bounds;

                for (int k = 0; k < segCount; ++k) {
                    if (cancel()) {
                        preparedCache = nextCache;
                        return FailGlobal(PathSectionStatus.Cancelled, "cancelled");
                    }

                    Vector2d A = pathPts[k];
                    Vector2d B = pathPts[k + 1];
                    double segStart = segStarts[k];
                    double segLen = segLens[k];
                    double segEnd = segEnds[k];

                    candidates.Clear();
                    var visitor = new CurtainTreeVisitor(A, B, UpAxis, candidates);
                    if (visitor.NextBox(ref rootBox, 0))
                        prep.Tree.DoTraversal(ref visitor);
                    candidateTotal += candidates.Count;

                    panelRecords.Clear();
                    for (int ci = 0; ci < candidates.Count; ++ci) {
                        int tid = candidates[ci];
                        Index3i tri = mesh.GetTriangle(tid);
                        Vector3d v0 = prep.VertsUvh[tri.a];
                        Vector3d v1 = prep.VertsUvh[tri.b];
                        Vector3d v2 = prep.VertsUvh[tri.c];
                        IntersectTriangleWithPanel(tid, v0, v1, v2, k, A, B, panelRecords, ref exactFallbacks);
                    }

                    if (panelRecords.Count == 0) {
                        AppendGap(allGaps, segStart, segEnd, prevEndCovered, false);
                        prevEndCovered = false;
                        continue;
                    }

                    // Sort in exact canonical path order: (t0, t1, h0, h1, Kind, TriangleId).
                    panelRecords.Sort((x, y) => ComparePending(x, y, A, B));

                    // Fast double value of every end point; UnifyEndpoints then gives shared points one value.
                    int m = panelRecords.Count;
                    var t0Dbl = new double[m];
                    var t1Dbl = new double[m];
                    var t0Exact = new bool[m];
                    var t1Exact = new bool[m];
                    var h0Dbl = new double[m];
                    var h1Dbl = new double[m];
                    var h0Exact = new bool[m];
                    var h1Exact = new bool[m];

                    for (int i = 0; i < m; ++i) {
                        PendingSegment rec = panelRecords[i];
                        t0Dbl[i] = ResolveDoubleParam(rec.T0, A, B, out t0Exact[i]);
                        t1Dbl[i] = ResolveDoubleParam(rec.T1, A, B, out t1Exact[i]);
                        h0Dbl[i] = ResolveDoubleHeight(rec.H0, A, B, out h0Exact[i]);
                        h1Dbl[i] = ResolveDoubleHeight(rec.H1, A, B, out h1Exact[i]);
                    }

                    UnifyEndpoints(panelRecords, A, B, t0Dbl, t1Dbl, t0Exact, t1Exact, h0Dbl, h1Dbl, h0Exact, h1Exact);

                    // Discover exact rational coverage gaps and refine any near-touching gap endpoints before emitting segments.
                    interiorGaps.Clear();
                    bool startCovered = panelRecords[0].T0.Kind == 0;
                    int curHiIdx = 0;
                    CurtainParam curHi = panelRecords[0].T1;
                    for (int i = 1; i < m; ++i) {
                        CurtainParam nextLo = panelRecords[i].T0;
                        int gapCmp = CompareParam(nextLo, curHi, A, B);
                        if (gapCmp > 0) {
                            interiorGaps.Add(new Index2i(curHiIdx, i));
                            curHiIdx = i;
                            curHi = panelRecords[i].T1;
                        } else if (CompareParam(panelRecords[i].T1, curHi, A, B) > 0) {
                            curHiIdx = i;
                            curHi = panelRecords[i].T1;
                        }
                    }
                    bool endCovered = curHi.Kind == 1;

                    // Emit segments and gaps from the same resolved station arrays so endpoints agree bit-for-bit.
                    var st0Arr = new double[m];
                    var st1Arr = new double[m];
                    for (int i = 0; i < m; ++i) {
                        PendingSegment rec = panelRecords[i];
                        double st0 = ParamToStation(rec.T0.Kind, t0Dbl[i], segStart, segLen, segEnd);
                        double st1 = ParamToStation(rec.T1.Kind, t1Dbl[i], segStart, segLen, segEnd);
                        st0Arr[i] = st0;
                        st1Arr[i] = st1;
                        // + 0.0: a vertex height -0.0 and an exact zero are the same point.
                        allSegments.Add(new PathSectionSegment(k, rec.TriangleId, rec.Kind, st0, h0Dbl[i] + 0.0, st1, h1Dbl[i] + 0.0));
                    }

                    if (!startCovered)
                        AppendGap(allGaps, segStart, st0Arr[0], prevEndCovered, false);
                    for (int gi = 0; gi < interiorGaps.Count; ++gi) {
                        Index2i pair = interiorGaps[gi];
                        double gStart = st1Arr[pair.a];
                        double gEnd = st0Arr[pair.b];
                        AppendGap(allGaps, gStart, gEnd, prevEndCovered, true);
                    }
                    if (!endCovered)
                        AppendGap(allGaps, st1Arr[curHiIdx], segEnd, prevEndCovered, true);
                    prevEndCovered = endCovered;
                }

                MeshPathSectionStatus mStatus = allSegments.Count > 0
                    ? MeshPathSectionStatus.Ok
                    : MeshPathSectionStatus.NoIntersection;
                results[mi] = new MeshPathSectionResult(
                    mi,
                    mStatus,
                    "",
                    allSegments.Count > 0 ? allSegments.AsReadOnly() : EmptySegments,
                    allGaps.Count > 0 ? allGaps.AsReadOnly() : EmptyGaps);
            }

            preparedCache = nextCache;
            LastCandidateTriangles = candidateTotal;
            LastExactOrientFallbacks = exactFallbacks;
            TotalLength = cumStation;
            Results = Array.AsReadOnly(results);

            if (anyMeshError) {
                Status = PathSectionStatus.PartialFailure;
                Message = firstError;
                return false;
            }

            Status = PathSectionStatus.Ok;
            Message = "";
            return true;
        }

        // Cache of validated vertex projections and AABB trees keyed by DMesh3 reference, invalidated on ShapeTimestamp or UpAxis change.
        Dictionary<DMesh3, PreparedMesh> preparedCache;

        sealed class PreparedMesh
        {
            public int ShapeTimestamp;
            public TerrainUpAxis UpAxis;
            public bool HasNonFinite;
            public int NonFiniteVertexId;
            public Vector3d[] VertsUvh;
            public DMeshAABBTree3 Tree;
        }

        bool TryGetOrPrepare(
            DMesh3 mesh,
            Func<bool> cancel,
            Dictionary<DMesh3, PreparedMesh> nextCache,
            out PreparedMesh prep)
        {
            if (nextCache.TryGetValue(mesh, out prep))
                return true;

            int stamp = mesh.ShapeTimestamp;
            if (preparedCache != null && preparedCache.TryGetValue(mesh, out prep) &&
                prep.ShapeTimestamp == stamp && prep.UpAxis == UpAxis) {
                nextCache[mesh] = prep;
                return true;
            }

            int maxV = mesh.MaxVertexID;
            var used = new bool[maxV];
            int checkedTris = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                if ((checkedTris & 4095) == 0 && cancel()) {
                    prep = null;
                    return false;
                }
                checkedTris++;
                Index3i t = mesh.GetTriangle(tid);
                used[t.a] = used[t.b] = used[t.c] = true;
            }

            var vertsUvh = new Vector3d[maxV];
            for (int vid = 0; vid < maxV; ++vid) {
                if (!used[vid] || !mesh.IsVertex(vid)) continue;
                if ((vid & 4095) == 0 && cancel()) {
                    prep = null;
                    return false;
                }
                Vector3d p = mesh.GetVertex(vid);
                if (!TerrainContours.IsFinite(p.x) || !TerrainContours.IsFinite(p.y) || !TerrainContours.IsFinite(p.z)) {
                    prep = new PreparedMesh {
                        ShapeTimestamp = stamp,
                        UpAxis = UpAxis,
                        HasNonFinite = true,
                        NonFiniteVertexId = vid
                    };
                    nextCache[mesh] = prep;
                    return true;
                }
                double pu, pv, ph;
                TerrainContours.ToPlanHeight(p, UpAxis, out pu, out pv, out ph);
                vertsUvh[vid] = new Vector3d(pu, pv, ph);
            }

            if (cancel()) {
                prep = null;
                return false;
            }

            var tree = new DMeshAABBTree3(mesh, autoBuild: false);
            tree.Build();

            prep = new PreparedMesh {
                ShapeTimestamp = stamp,
                UpAxis = UpAxis,
                HasNonFinite = false,
                NonFiniteVertexId = -1,
                VertsUvh = vertsUvh,
                Tree = tree
            };
            nextCache[mesh] = prep;
            return true;
        }

        // Zero-allocation DMeshAABBTree3 visitor pruning boxes in plan view with exact Orient2d.
        struct CurtainTreeVisitor : DMeshAABBTree3.ITreeVisitor
        {
            readonly Vector2d A, B;
            readonly double SegMinU, SegMaxU, SegMinV, SegMaxV;
            readonly bool DuPos, DvNeg;
            readonly TerrainUpAxis Axis;
            readonly List<int> OutCandidates;

            public CurtainTreeVisitor(Vector2d a, Vector2d b, TerrainUpAxis axis, List<int> outCandidates)
            {
                A = a;
                B = b;
                SegMinU = a.x <= b.x ? a.x : b.x;
                SegMaxU = a.x >= b.x ? a.x : b.x;
                SegMinV = a.y <= b.y ? a.y : b.y;
                SegMaxV = a.y >= b.y ? a.y : b.y;
                DuPos = b.x >= a.x;
                DvNeg = b.y < a.y;
                Axis = axis;
                OutCandidates = outCandidates;
            }

            public bool NextBox(ref AxisAlignedBox3d box, int depth)
            {
                double minU, maxU, minV, maxV;
                switch (Axis) {
                    case TerrainUpAxis.Z:
                        minU = box.Min.x; maxU = box.Max.x;
                        minV = box.Min.y; maxV = box.Max.y;
                        break;
                    case TerrainUpAxis.Y:
                        minU = box.Min.z; maxU = box.Max.z;
                        minV = box.Min.x; maxV = box.Max.x;
                        break;
                    default:
                        minU = box.Min.y; maxU = box.Max.y;
                        minV = box.Min.z; maxV = box.Max.z;
                        break;
                }

                if (!TerrainContours.IsFinite(minU) || !TerrainContours.IsFinite(maxU) ||
                    !TerrainContours.IsFinite(minV) || !TerrainContours.IsFinite(maxV))
                    return true;

                if (maxU < SegMinU || minU > SegMaxU || maxV < SegMinV || minV > SegMaxV)
                    return false;

                // Exact separating test against line AB using the two extreme box corners of the linear determinant.
                double minCornerU = DvNeg ? minU : maxU;
                double minCornerV = DuPos ? minV : maxV;
                if (ExactPredicates.Orient2d(A, B, new Vector2d(minCornerU, minCornerV)) > 0)
                    return false;

                double maxCornerU = DvNeg ? maxU : minU;
                double maxCornerV = DuPos ? maxV : minV;
                if (ExactPredicates.Orient2d(A, B, new Vector2d(maxCornerU, maxCornerV)) < 0)
                    return false;

                return true;
            }

            public void NextTriangle(int tID)
            {
                OutCandidates.Add(tID);
            }
        }

        // Exact rational fraction Num / Den with Den > 0 (used on exact fallback and coplanar triangle clipping).
        readonly struct ExactFrac
        {
            public readonly BigInteger Num;
            public readonly BigInteger Den;

            public ExactFrac(BigInteger num, BigInteger den)
            {
                if (den.Sign < 0) {
                    Num = -num;
                    Den = -den;
                } else {
                    Num = num;
                    Den = den;
                }
            }

            public static readonly ExactFrac Zero = new ExactFrac(BigInteger.Zero, BigInteger.One);
            public static readonly ExactFrac One = new ExactFrac(BigInteger.One, BigInteger.One);

            public bool IsZero { get { return Num.IsZero; } }

            public static int Compare(ExactFrac a, ExactFrac b)
            {
                return (a.Num * b.Den).CompareTo(b.Num * a.Den);
            }

            public static bool Equal(ExactFrac a, ExactFrac b)
            {
                return a.Num * b.Den == b.Num * a.Den;
            }

            public static ExactFrac Sub(ExactFrac a, ExactFrac b)
            {
                if (a.Den == b.Den)
                    return new ExactFrac(a.Num - b.Num, a.Den);
                return new ExactFrac(a.Num * b.Den - b.Num * a.Den, a.Den * b.Den);
            }

            public static ExactFrac Add(ExactFrac a, ExactFrac b)
            {
                if (a.Den == b.Den)
                    return new ExactFrac(a.Num + b.Num, a.Den);
                return new ExactFrac(a.Num * b.Den + b.Num * a.Den, a.Den * b.Den);
            }

            public static ExactFrac Mul(ExactFrac a, ExactFrac b)
            {
                return new ExactFrac(a.Num * b.Num, a.Den * b.Den);
            }

            public static ExactFrac Div(ExactFrac a, ExactFrac b)
            {
                return new ExactFrac(a.Num * b.Den, a.Den * b.Num);
            }

            public static ExactFrac Normalize(ExactFrac f)
            {
                if (f.Num.IsZero) return Zero;
                BigInteger g = BigInteger.GreatestCommonDivisor(BigInteger.Abs(f.Num), f.Den);
                return g > BigInteger.One ? new ExactFrac(f.Num / g, f.Den / g) : f;
            }
        }

        // Exact parameter t in [0, 1] along path segment AB with fast error-bounded double approximation.
        struct CurtainParam
        {
            // 0 = exact 0 (A), 1 = exact 1 (B), 2 = exact vertex P0 on line AB (0 < t < 1),
            // 3 = strict edge crossing (P0, P1) with line AB (0 < t < 1), 4 = exact BigInteger fraction (0 < t < 1).
            public byte Kind;
            public Vector2d P0, P1;
            public double Approx;
            public double Err;
            public bool NeedsExact;
            public BigInteger ExactNum;
            public BigInteger ExactDen;

            public static CurtainParam Zero { get { return new CurtainParam { Kind = 0, Approx = 0.0, Err = 0.0 }; } }
            public static CurtainParam One { get { return new CurtainParam { Kind = 1, Approx = 1.0, Err = 0.0 }; } }
        }

        // Exact height h along UpAxis with fast error-bounded double approximation.
        struct CurtainHeight
        {
            // 0 = exact double Approx (Err = 0),
            // 1 = edge crossing height along canonicalized (V0, V1) crossing line AB,
            // 2 = exact BigInteger rational (ExactNum / ExactDen) * 2^ExactExp.
            public byte Kind;
            public Vector3d V0, V1;
            public double Approx;
            public double Err;
            public bool NeedsExact;
            public BigInteger ExactNum;
            public BigInteger ExactDen;
            public int ExactExp;

            public static CurtainHeight FromExactDouble(double h)
            {
                return new CurtainHeight { Kind = 0, Approx = h, Err = 0.0, NeedsExact = false };
            }

            public static CurtainHeight FromExactRational(BigInteger num, BigInteger den, int exp)
            {
                if (den.Sign < 0) { num = -num; den = -den; }
                double val = ExactPoint3.ToDouble(num, den, exp);
                return new CurtainHeight {
                    Kind = 2,
                    Approx = val,
                    Err = 0.0,
                    NeedsExact = false,
                    ExactNum = num,
                    ExactDen = den,
                    ExactExp = exp
                };
            }
        }

        struct PendingSegment
        {
            public int TriangleId;
            public PathSectionSegmentKind Kind;
            public CurtainParam T0, T1;
            public CurtainHeight H0, H1;
            public bool SameT;
            public bool SameH;
        }

        // Position bucket of an exact parameter t relative to [0, 1]: -1 (<0), 0 (==0), 1 ((0,1)), 2 (==1), 3 (>1).
        const int BucketBelow = -1;
        const int BucketZero = 0;
        const int BucketInside = 1;
        const int BucketOne = 2;
        const int BucketAbove = 3;

        static void IntersectTriangleWithPanel(
            int tid, Vector3d v0, Vector3d v1, Vector3d v2,
            int pathSegIndex, Vector2d A, Vector2d B,
            List<PendingSegment> output,
            ref long exactFallbacks)
        {
            Vector2d p0 = new Vector2d(v0.x, v0.y);
            Vector2d p1 = new Vector2d(v1.x, v1.y);
            Vector2d p2 = new Vector2d(v2.x, v2.y);

            int s0 = ExactPredicates.Orient2d(A, B, p0);
            int s1 = ExactPredicates.Orient2d(A, B, p1);
            int s2 = ExactPredicates.Orient2d(A, B, p2);

            // Case 0: strictly on one side of the vertical plane.
            if ((s0 > 0 && s1 > 0 && s2 > 0) || (s0 < 0 && s1 < 0 && s2 < 0))
                return;

            // Case 4: all 3 vertices lie in the curtain plane (coplanar vertical triangle).
            if (s0 == 0 && s1 == 0 && s2 == 0) {
                HandleCoplanarTriangle(tid, v0, v1, v2, A, B, output);
                return;
            }

            // Count zeros and check for transverse crossing.
            bool hasPos = (s0 > 0) || (s1 > 0) || (s2 > 0);
            bool hasNeg = (s0 < 0) || (s1 < 0) || (s2 < 0);

            // Case 1: transverse crossing (vertices strictly on both sides).
            if (hasPos && hasNeg) {
                HandleTransverseCrossing(tid, v0, v1, v2, s0, s1, s2, A, B, output, ref exactFallbacks);
                return;
            }

            // Remaining cases: vertices on plane + remaining vertex/vertices strictly on ONE side.
            int zeroCount = (s0 == 0 ? 1 : 0) + (s1 == 0 ? 1 : 0) + (s2 == 0 ? 1 : 0);

            // Case 2: exactly 1 vertex in curtain, other 2 strictly on the same side.
            if (zeroCount == 1) {
                Vector3d zv = (s0 == 0) ? v0 : ((s1 == 0) ? v1 : v2);
                Vector2d zp = new Vector2d(zv.x, zv.y);
                int bucket = ClassifyVertexParam(zp, A, B);
                if (bucket < BucketZero || bucket > BucketOne)
                    return;
                CurtainParam t = MakeVertexParam(zp, bucket, A, B);
                CurtainHeight h = CurtainHeight.FromExactDouble(zv.z);
                output.Add(new PendingSegment {
                    TriangleId = tid,
                    Kind = PathSectionSegmentKind.VertexInCurtain,
                    T0 = t, T1 = t,
                    H0 = h, H1 = h,
                    SameT = true,
                    SameH = true
                });
                return;
            }

            // Case 3: exactly 2 vertices in curtain, 3rd strictly off plane.
            Vector3d ea, eb;
            if (s0 != 0) { ea = v1; eb = v2; }
            else if (s1 != 0) { ea = v0; eb = v2; }
            else { ea = v0; eb = v1; }
            HandleEdgeInCurtain(tid, ea, eb, A, B, output);
        }

        static void HandleTransverseCrossing(
            int tid,
            Vector3d v0, Vector3d v1, Vector3d v2,
            int s0, int s1, int s2,
            Vector2d A, Vector2d B,
            List<PendingSegment> output,
            ref long exactFallbacks)
        {
            // Determine the two crossing points Qa and Qb on the vertical plane AB.
            int bucketA, bucketB;
            CurtainParam paramA = default(CurtainParam), paramB = default(CurtainParam);
            CurtainHeight heightA = default(CurtainHeight), heightB = default(CurtainHeight);

            if (s0 == 0 || s1 == 0 || s2 == 0) {
                // (0, +1, -1): 1 vertex on plane + opposite edge crossing.
                Vector3d zv, pv, nv;
                int sp, sn;
                if (s0 == 0) { zv = v0; pv = v1; sp = s1; nv = v2; sn = s2; }
                else if (s1 == 0) { zv = v1; pv = v0; sp = s0; nv = v2; sn = s2; }
                else { zv = v2; pv = v0; sp = s0; nv = v1; sn = s1; }

                Vector2d zp = new Vector2d(zv.x, zv.y);
                bucketA = ClassifyVertexParam(zp, A, B);
                if (bucketA >= BucketZero && bucketA <= BucketOne) {
                    paramA = MakeVertexParam(zp, bucketA, A, B);
                    heightA = CurtainHeight.FromExactDouble(zv.z);
                }

                ClassifyAndBuildEdgeCrossing(pv, sp, nv, sn, A, B, out bucketB, out paramB, out heightB, ref exactFallbacks);
            } else {
                // (+1, +1, -1) or (-1, -1, +1): 1 alone vertex vs 2 vertices on the opposite side.
                Vector3d alone, o1, o2;
                int sAlone, sO1, sO2;
                if ((s0 > 0) != (s1 > 0) && (s0 > 0) != (s2 > 0)) {
                    alone = v0; sAlone = s0; o1 = v1; sO1 = s1; o2 = v2; sO2 = s2;
                } else if ((s1 > 0) != (s0 > 0) && (s1 > 0) != (s2 > 0)) {
                    alone = v1; sAlone = s1; o1 = v0; sO1 = s0; o2 = v2; sO2 = s2;
                } else {
                    alone = v2; sAlone = s2; o1 = v0; sO1 = s0; o2 = v1; sO2 = s1;
                }

                ClassifyAndBuildEdgeCrossing(alone, sAlone, o1, sO1, A, B, out bucketA, out paramA, out heightA, ref exactFallbacks);
                ClassifyAndBuildEdgeCrossing(alone, sAlone, o2, sO2, A, B, out bucketB, out paramB, out heightB, ref exactFallbacks);
            }

            // Quick reject: both strictly below 0 or both strictly above 1.
            if ((bucketA == BucketBelow && bucketB == BucketBelow) ||
                (bucketA == BucketAbove && bucketB == BucketAbove))
                return;

            // Check whether the triangle is vertical in plan (t_a == t_b iff Orient2d(v0, v1, v2) == 0).
            Vector2d p0 = new Vector2d(v0.x, v0.y);
            Vector2d p1 = new Vector2d(v1.x, v1.y);
            Vector2d p2 = new Vector2d(v2.x, v2.y);
            int triOrient = ExactPredicates.Orient2d(p0, p1, p2);
            if (triOrient == 0) {
                // Vertical triangle crossing transversely at a single parameter t* (bucketA == bucketB in [0, 1]).
                int hCmp = CompareHeight(heightA, heightB, A, B);
                if (hCmp == 0) {
                    output.Add(new PendingSegment {
                        TriangleId = tid,
                        Kind = PathSectionSegmentKind.PointTouch,
                        T0 = paramA, T1 = paramA,
                        H0 = heightA, H1 = heightA,
                        SameT = true,
                        SameH = true
                    });
                } else {
                    CurtainHeight hLo = hCmp < 0 ? heightA : heightB;
                    CurtainHeight hHi = hCmp < 0 ? heightB : heightA;
                    output.Add(new PendingSegment {
                        TriangleId = tid,
                        Kind = PathSectionSegmentKind.VerticalCrossing,
                        T0 = paramA, T1 = paramA,
                        H0 = hLo, H1 = hHi,
                        SameT = true,
                        SameH = false
                    });
                }
                return;
            }

            // Non-vertical triangle: guaranteed exact t_a != t_b.
            // Touch only at panel start t = 0 (one == 0, other < 0) or panel end t = 1 (one == 1, other > 1).
            if ((bucketA == BucketZero && bucketB == BucketBelow) ||
                (bucketB == BucketZero && bucketA == BucketBelow)) {
                CurtainParam ptT = CurtainParam.Zero;
                CurtainHeight ptH = (bucketA == BucketZero) ? heightA : heightB;
                output.Add(new PendingSegment {
                    TriangleId = tid,
                    Kind = PathSectionSegmentKind.PointTouch,
                    T0 = ptT, T1 = ptT,
                    H0 = ptH, H1 = ptH,
                    SameT = true,
                    SameH = true
                });
                return;
            }
            if ((bucketA == BucketOne && bucketB == BucketAbove) ||
                (bucketB == BucketOne && bucketA == BucketAbove)) {
                CurtainParam ptT = CurtainParam.One;
                CurtainHeight ptH = (bucketA == BucketOne) ? heightA : heightB;
                output.Add(new PendingSegment {
                    TriangleId = tid,
                    Kind = PathSectionSegmentKind.PointTouch,
                    T0 = ptT, T1 = ptT,
                    H0 = ptH, H1 = ptH,
                    SameT = true,
                    SameH = true
                });
                return;
            }

            // Strictly positive-length crossing segment clipped to [0, 1]: exact t0 < t1.
            CurtainParam tLo, tHi;
            CurtainHeight hStart, hEnd;

            if (bucketA < bucketB) {
                tLo = bucketA == BucketBelow ? CurtainParam.Zero : paramA;
                hStart = bucketA == BucketBelow ? EvaluateTriangleHeightAtPointExact(v0, v1, v2, A) : heightA;
                tHi = bucketB == BucketAbove ? CurtainParam.One : paramB;
                hEnd = bucketB == BucketAbove ? EvaluateTriangleHeightAtPointExact(v0, v1, v2, B) : heightB;
            } else if (bucketB < bucketA) {
                tLo = bucketB == BucketBelow ? CurtainParam.Zero : paramB;
                hStart = bucketB == BucketBelow ? EvaluateTriangleHeightAtPointExact(v0, v1, v2, A) : heightB;
                tHi = bucketA == BucketAbove ? CurtainParam.One : paramA;
                hEnd = bucketA == BucketAbove ? EvaluateTriangleHeightAtPointExact(v0, v1, v2, B) : heightA;
            } else {
                // Both strictly inside (0, 1) and t_a != t_b.
                int cmp = CompareParam(paramA, paramB, A, B);
                if (cmp < 0) {
                    tLo = paramA; hStart = heightA;
                    tHi = paramB; hEnd = heightB;
                } else {
                    tLo = paramB; hStart = heightB;
                    tHi = paramA; hEnd = heightA;
                }
            }

            output.Add(new PendingSegment {
                TriangleId = tid,
                Kind = PathSectionSegmentKind.Crossing,
                T0 = tLo, T1 = tHi,
                H0 = hStart, H1 = hEnd,
                SameT = false,
                SameH = false
            });
        }

        static void HandleEdgeInCurtain(
            int tid, Vector3d va, Vector3d vb,
            Vector2d A, Vector2d B,
            List<PendingSegment> output)
        {
            // Canonicalize edge orientation by (u, v, h) so adjacent triangles agree bit-for-bit.
            if (CompareUVH(va, vb) > 0) {
                Vector3d tmp = va; va = vb; vb = tmp;
            }

            Vector2d pa = new Vector2d(va.x, va.y);
            Vector2d pb = new Vector2d(vb.x, vb.y);
            int ba = ClassifyVertexParam(pa, A, B);
            int bb = ClassifyVertexParam(pb, A, B);

            if ((ba == BucketBelow && bb == BucketBelow) ||
                (ba == BucketAbove && bb == BucketAbove))
                return;

            // Vertical edge or coincident vertices in curtain (pa == pb).
            if (pa.x == pb.x && pa.y == pb.y) {
                CurtainParam t = MakeVertexParam(pa, ba, A, B);
                if (va.z == vb.z) {
                    CurtainHeight h = CurtainHeight.FromExactDouble(va.z);
                    output.Add(new PendingSegment {
                        TriangleId = tid,
                        Kind = PathSectionSegmentKind.PointTouch,
                        T0 = t, T1 = t,
                        H0 = h, H1 = h,
                        SameT = true,
                        SameH = true
                    });
                } else {
                    double hLo = va.z < vb.z ? va.z : vb.z;
                    double hHi = va.z < vb.z ? vb.z : va.z;
                    output.Add(new PendingSegment {
                        TriangleId = tid,
                        Kind = PathSectionSegmentKind.EdgeInCurtain,
                        T0 = t, T1 = t,
                        H0 = CurtainHeight.FromExactDouble(hLo),
                        H1 = CurtainHeight.FromExactDouble(hHi),
                        SameT = true,
                        SameH = false
                    });
                }
                return;
            }

            // Order endpoints along the path direction A -> B (strictly increasing t).
            if (ComparePointsAlongLine(pa, pb, A, B) > 0) {
                Vector3d tv = va; va = vb; vb = tv;
                Vector2d tp = pa; pa = pb; pb = tp;
                int tb = ba; ba = bb; bb = tb;
            }

            // Touches only at t = 0 or t = 1.
            if (bb == BucketZero) {
                CurtainParam t0 = CurtainParam.Zero;
                CurtainHeight h = CurtainHeight.FromExactDouble(vb.z);
                output.Add(new PendingSegment {
                    TriangleId = tid,
                    Kind = PathSectionSegmentKind.PointTouch,
                    T0 = t0, T1 = t0,
                    H0 = h, H1 = h,
                    SameT = true,
                    SameH = true
                });
                return;
            }
            if (ba == BucketOne) {
                CurtainParam t1 = CurtainParam.One;
                CurtainHeight h = CurtainHeight.FromExactDouble(va.z);
                output.Add(new PendingSegment {
                    TriangleId = tid,
                    Kind = PathSectionSegmentKind.PointTouch,
                    T0 = t1, T1 = t1,
                    H0 = h, H1 = h,
                    SameT = true,
                    SameH = true
                });
                return;
            }

            // Non-degenerate clipped 1D segment along the curtain.
            CurtainParam pStart = ba == BucketBelow ? CurtainParam.Zero : MakeVertexParam(pa, ba, A, B);
            CurtainHeight hStart = ba == BucketBelow
                ? EvaluateCollinearEdgeHeightExact(va, vb, A)
                : CurtainHeight.FromExactDouble(va.z);

            CurtainParam pEnd = bb == BucketAbove ? CurtainParam.One : MakeVertexParam(pb, bb, A, B);
            CurtainHeight hEnd = bb == BucketAbove
                ? EvaluateCollinearEdgeHeightExact(va, vb, B)
                : CurtainHeight.FromExactDouble(vb.z);

            output.Add(new PendingSegment {
                TriangleId = tid,
                Kind = PathSectionSegmentKind.EdgeInCurtain,
                T0 = pStart, T1 = pEnd,
                H0 = hStart, H1 = hEnd,
                SameT = false,
                SameH = false
            });
        }

        static void HandleCoplanarTriangle(
            int tid, Vector3d v0, Vector3d v1, Vector3d v2,
            Vector2d A, Vector2d B,
            List<PendingSegment> output)
        {
            // Express all 3 vertices in exact (t, h) using a shared base exponent for h (2^k invariant).
            bool useX = TerrainProfile.UseXAxis(A, B);
            double aC = useX ? A.x : A.y;
            double bC = useX ? B.x : B.y;
            double c0 = useX ? v0.x : v0.y;
            double c1 = useX ? v1.x : v1.y;
            double c2 = useX ? v2.x : v2.y;

            int tMinExp = int.MaxValue;
            TerrainProfile.AccumMinExp(aC, ref tMinExp);
            TerrainProfile.AccumMinExp(bC, ref tMinExp);
            TerrainProfile.AccumMinExp(c0, ref tMinExp);
            TerrainProfile.AccumMinExp(c1, ref tMinExp);
            TerrainProfile.AccumMinExp(c2, ref tMinExp);
            if (tMinExp == int.MaxValue) tMinExp = 0;

            BigInteger ai = TerrainProfile.ScaledInt(aC, tMinExp);
            BigInteger bi = TerrainProfile.ScaledInt(bC, tMinExp);
            BigInteger denT = bi - ai;
            ExactFrac t0 = ExactFrac.Normalize(new ExactFrac(TerrainProfile.ScaledInt(c0, tMinExp) - ai, denT));
            ExactFrac t1 = ExactFrac.Normalize(new ExactFrac(TerrainProfile.ScaledInt(c1, tMinExp) - ai, denT));
            ExactFrac t2 = ExactFrac.Normalize(new ExactFrac(TerrainProfile.ScaledInt(c2, tMinExp) - ai, denT));

            int hMinExp = int.MaxValue;
            TerrainProfile.AccumMinExp(v0.z, ref hMinExp);
            TerrainProfile.AccumMinExp(v1.z, ref hMinExp);
            TerrainProfile.AccumMinExp(v2.z, ref hMinExp);
            if (hMinExp == int.MaxValue) hMinExp = 0;

            ExactFrac h0 = new ExactFrac(TerrainProfile.ScaledInt(v0.z, hMinExp), BigInteger.One);
            ExactFrac h1 = new ExactFrac(TerrainProfile.ScaledInt(v1.z, hMinExp), BigInteger.One);
            ExactFrac h2 = new ExactFrac(TerrainProfile.ScaledInt(v2.z, hMinExp), BigInteger.One);

            var pt0 = new ExactPt2(t0, h0);
            var pt1 = new ExactPt2(t1, h1);
            var pt2 = new ExactPt2(t2, h2);

            // Check exact signed 2D area in (t, h)-space.
            ExactFrac twiceArea = ExactFrac.Sub(
                ExactFrac.Mul(ExactFrac.Sub(pt1.T, pt0.T), ExactFrac.Sub(pt2.H, pt0.H)),
                ExactFrac.Mul(ExactFrac.Sub(pt1.H, pt0.H), ExactFrac.Sub(pt2.T, pt0.T)));

            if (twiceArea.IsZero) {
                // Collinear or coincident coplanar triangle: convex hull is segment [minPt, maxPt].
                ExactPt2 lo = pt0, hi = pt0;
                if (ExactPt2.Compare(pt1, lo) < 0) lo = pt1;
                if (ExactPt2.Compare(pt2, lo) < 0) lo = pt2;
                if (ExactPt2.Compare(pt1, hi) > 0) hi = pt1;
                if (ExactPt2.Compare(pt2, hi) > 0) hi = pt2;

                ExactPt2 cLo, cHi;
                if (!ClipExactSegmentToUnitT(lo, hi, out cLo, out cHi))
                    return;

                bool isPoint = ExactPt2.Equal(cLo, cHi);
                EmitExactCoplanarEdge(
                    tid,
                    isPoint ? PathSectionSegmentKind.PointTouch : PathSectionSegmentKind.TriangleInCurtain,
                    cLo, cHi, hMinExp, output);
                return;
            }

            // Positive-area coplanar triangle: Sutherland-Hodgman clip against t >= 0 and t <= 1.
            var poly = new List<ExactPt2>(6);
            if (twiceArea.Num.Sign > 0) {
                poly.Add(pt0); poly.Add(pt1); poly.Add(pt2);
            } else {
                poly.Add(pt0); poly.Add(pt2); poly.Add(pt1);
            }

            poly = ClipPolygonTGeZero(poly);
            poly = ClipPolygonTLeOne(poly);

            if (poly.Count == 0)
                return;
            if (poly.Count == 1) {
                EmitExactCoplanarEdge(tid, PathSectionSegmentKind.PointTouch, poly[0], poly[0], hMinExp, output);
                return;
            }
            if (poly.Count == 2) {
                EmitExactCoplanarEdge(tid, PathSectionSegmentKind.TriangleInCurtain, poly[0], poly[1], hMinExp, output);
                return;
            }

            // Positive-area clipped convex polygon (3, 4, or 5 vertices): emit all m boundary edges.
            int m = poly.Count;
            for (int i = 0; i < m; ++i) {
                EmitExactCoplanarEdge(tid, PathSectionSegmentKind.TriangleInCurtain, poly[i], poly[(i + 1) % m], hMinExp, output);
            }
        }

        readonly struct ExactPt2
        {
            public readonly ExactFrac T;
            public readonly ExactFrac H;

            public ExactPt2(ExactFrac t, ExactFrac h)
            {
                T = t;
                H = h;
            }

            public static int Compare(ExactPt2 a, ExactPt2 b)
            {
                int c = ExactFrac.Compare(a.T, b.T);
                return c != 0 ? c : ExactFrac.Compare(a.H, b.H);
            }

            public static bool Equal(ExactPt2 a, ExactPt2 b)
            {
                return ExactFrac.Equal(a.T, b.T) && ExactFrac.Equal(a.H, b.H);
            }
        }

        static bool ClipExactSegmentToUnitT(ExactPt2 p0, ExactPt2 p1, out ExactPt2 out0, out ExactPt2 out1)
        {
            if (ExactFrac.Compare(p0.T, p1.T) == 0) {
                if (p0.T.Num.Sign < 0 || ExactFrac.Compare(p0.T, ExactFrac.One) > 0) {
                    out0 = default(ExactPt2); out1 = default(ExactPt2);
                    return false;
                }
                if (ExactFrac.Compare(p0.H, p1.H) <= 0) { out0 = p0; out1 = p1; }
                else { out0 = p1; out1 = p0; }
                return true;
            }

            if (ExactFrac.Compare(p0.T, p1.T) > 0) {
                ExactPt2 tmp = p0; p0 = p1; p1 = tmp;
            }

            if (p1.T.Num.Sign < 0 || ExactFrac.Compare(p0.T, ExactFrac.One) > 0) {
                out0 = default(ExactPt2); out1 = default(ExactPt2);
                return false;
            }

            ExactFrac dt = ExactFrac.Sub(p1.T, p0.T);
            ExactFrac dh = ExactFrac.Sub(p1.H, p0.H);

            if (p0.T.Num.Sign < 0) {
                ExactFrac alpha = ExactFrac.Div(ExactFrac.Sub(ExactFrac.Zero, p0.T), dt);
                ExactFrac ch = ExactFrac.Normalize(ExactFrac.Add(p0.H, ExactFrac.Mul(alpha, dh)));
                out0 = new ExactPt2(ExactFrac.Zero, ch);
            } else {
                out0 = p0;
            }

            if (ExactFrac.Compare(p1.T, ExactFrac.One) > 0) {
                ExactFrac alpha = ExactFrac.Div(ExactFrac.Sub(ExactFrac.One, p0.T), dt);
                ExactFrac ch = ExactFrac.Normalize(ExactFrac.Add(p0.H, ExactFrac.Mul(alpha, dh)));
                out1 = new ExactPt2(ExactFrac.One, ch);
            } else {
                out1 = p1;
            }

            if (ExactFrac.Compare(out0.T, out1.T) == 0)
                out1 = out0;
            return true;
        }

        static List<ExactPt2> ClipPolygonTGeZero(List<ExactPt2> poly)
        {
            if (poly.Count == 0) return poly;
            var result = new List<ExactPt2>(poly.Count + 2);
            int n = poly.Count;
            for (int i = 0; i < n; ++i) {
                ExactPt2 cur = poly[i];
                ExactPt2 nxt = poly[(i + 1) % n];
                bool curIn = cur.T.Num.Sign >= 0;
                bool nxtIn = nxt.T.Num.Sign >= 0;
                if (curIn) result.Add(cur);
                if (curIn != nxtIn) {
                    ExactFrac alpha = ExactFrac.Div(ExactFrac.Sub(ExactFrac.Zero, cur.T), ExactFrac.Sub(nxt.T, cur.T));
                    ExactFrac ch = ExactFrac.Normalize(ExactFrac.Add(cur.H, ExactFrac.Mul(alpha, ExactFrac.Sub(nxt.H, cur.H))));
                    result.Add(new ExactPt2(ExactFrac.Zero, ch));
                }
            }
            return DedupExactRing(result);
        }

        static List<ExactPt2> ClipPolygonTLeOne(List<ExactPt2> poly)
        {
            if (poly.Count == 0) return poly;
            var result = new List<ExactPt2>(poly.Count + 2);
            int n = poly.Count;
            for (int i = 0; i < n; ++i) {
                ExactPt2 cur = poly[i];
                ExactPt2 nxt = poly[(i + 1) % n];
                bool curIn = ExactFrac.Compare(cur.T, ExactFrac.One) <= 0;
                bool nxtIn = ExactFrac.Compare(nxt.T, ExactFrac.One) <= 0;
                if (curIn) result.Add(cur);
                if (curIn != nxtIn) {
                    ExactFrac alpha = ExactFrac.Div(ExactFrac.Sub(ExactFrac.One, cur.T), ExactFrac.Sub(nxt.T, cur.T));
                    ExactFrac ch = ExactFrac.Normalize(ExactFrac.Add(cur.H, ExactFrac.Mul(alpha, ExactFrac.Sub(nxt.H, cur.H))));
                    result.Add(new ExactPt2(ExactFrac.One, ch));
                }
            }
            return DedupExactRing(result);
        }

        static List<ExactPt2> DedupExactRing(List<ExactPt2> pts)
        {
            if (pts.Count == 0) return pts;
            var dedup = new List<ExactPt2>(pts.Count);
            for (int i = 0; i < pts.Count; ++i) {
                if (dedup.Count == 0 || !ExactPt2.Equal(pts[i], dedup[dedup.Count - 1]))
                    dedup.Add(pts[i]);
            }
            if (dedup.Count > 1 && ExactPt2.Equal(dedup[dedup.Count - 1], dedup[0]))
                dedup.RemoveAt(dedup.Count - 1);
            if (dedup.Count <= 2)
                return dedup;

            // Remove redundant collinear interior vertices along the convex ring.
            bool changed = true;
            while (changed && dedup.Count >= 3) {
                changed = false;
                int m = dedup.Count;
                var cleaned = new List<ExactPt2>(m);
                for (int i = 0; i < m; ++i) {
                    ExactPt2 prev = dedup[(i + m - 1) % m];
                    ExactPt2 cur = dedup[i];
                    ExactPt2 nxt = dedup[(i + 1) % m];
                    ExactFrac cross = ExactFrac.Sub(
                        ExactFrac.Mul(ExactFrac.Sub(cur.T, prev.T), ExactFrac.Sub(nxt.H, cur.H)),
                        ExactFrac.Mul(ExactFrac.Sub(cur.H, prev.H), ExactFrac.Sub(nxt.T, cur.T)));
                    if (cross.IsZero) changed = true;
                    else cleaned.Add(cur);
                }
                if (cleaned.Count == 0) {
                    ExactPt2 lo = dedup[0], hi = dedup[0];
                    for (int i = 1; i < dedup.Count; ++i) {
                        if (ExactPt2.Compare(dedup[i], lo) < 0) lo = dedup[i];
                        if (ExactPt2.Compare(dedup[i], hi) > 0) hi = dedup[i];
                    }
                    dedup.Clear();
                    dedup.Add(lo);
                    if (!ExactPt2.Equal(lo, hi)) dedup.Add(hi);
                    return dedup;
                }
                dedup = cleaned;
            }
            return dedup;
        }

        static void EmitExactCoplanarEdge(
            int tid, PathSectionSegmentKind kind,
            ExactPt2 a, ExactPt2 b, int hExp,
            List<PendingSegment> output)
        {
            if (ExactPt2.Compare(a, b) > 0) {
                ExactPt2 tmp = a; a = b; b = tmp;
            }

            bool sameT = ExactFrac.Equal(a.T, b.T);
            bool sameH = ExactFrac.Equal(a.H, b.H);
            CurtainParam t0 = MakeExactRationalParam(a.T);
            CurtainParam t1 = sameT ? t0 : MakeExactRationalParam(b.T);
            CurtainHeight h0 = CurtainHeight.FromExactRational(a.H.Num, a.H.Den, hExp);
            CurtainHeight h1 = sameH ? h0 : CurtainHeight.FromExactRational(b.H.Num, b.H.Den, hExp);

            output.Add(new PendingSegment {
                TriangleId = tid,
                Kind = kind,
                T0 = t0, T1 = t1,
                H0 = h0, H1 = h1,
                SameT = sameT,
                SameH = sameH
            });
        }

        static CurtainParam MakeExactRationalParam(ExactFrac t)
        {
            if (t.IsZero) return CurtainParam.Zero;
            if (t.Num == t.Den) return CurtainParam.One;
            double dbl = ExactPoint3.ToDouble(t.Num, t.Den, 0);
            return new CurtainParam {
                Kind = 4,
                Approx = dbl,
                Err = 0.0,
                NeedsExact = false,
                ExactNum = t.Num,
                ExactDen = t.Den
            };
        }

        static int ClassifyVertexParam(Vector2d V, Vector2d A, Vector2d B)
        {
            if (V.x == A.x && V.y == A.y) return BucketZero;
            if (V.x == B.x && V.y == B.y) return BucketOne;

            bool useX = TerrainProfile.UseXAxis(A, B);
            double ac = useX ? A.x : A.y;
            double bc = useX ? B.x : B.y;
            double vc = useX ? V.x : V.y;
            if (bc > ac) {
                if (vc < ac) return BucketBelow;
                if (vc == ac) return BucketZero;
                if (vc < bc) return BucketInside;
                if (vc == bc) return BucketOne;
                return BucketAbove;
            } else {
                if (vc > ac) return BucketBelow;
                if (vc == ac) return BucketZero;
                if (vc > bc) return BucketInside;
                if (vc == bc) return BucketOne;
                return BucketAbove;
            }
        }

        static int ComparePointsAlongLine(Vector2d pa, Vector2d pb, Vector2d A, Vector2d B)
        {
            bool useX = TerrainProfile.UseXAxis(A, B);
            if (useX)
                return B.x > A.x ? pa.x.CompareTo(pb.x) : pb.x.CompareTo(pa.x);
            return B.y > A.y ? pa.y.CompareTo(pb.y) : pb.y.CompareTo(pa.y);
        }

        static bool WouldUnderflowShift(double val, double minNormalThreshold)
        {
            return val != 0.0 && Math.Abs(val) < minNormalThreshold;
        }

        static CurtainParam MakeVertexParam(Vector2d V, int bucket, Vector2d A, Vector2d B)
        {
            if (bucket == BucketZero) return CurtainParam.Zero;
            if (bucket == BucketOne) return CurtainParam.One;

            bool useX = TerrainProfile.UseXAxis(A, B);
            double ac = useX ? A.x : A.y;
            double bc = useX ? B.x : B.y;
            double vc = useX ? V.x : V.y;

            double maxAbs = Math.Max(Math.Abs(ac), Math.Max(Math.Abs(bc), Math.Abs(vc)));
            double approx;
            bool needsExact;
            double err;
            if (maxAbs == 0.0) {
                approx = 0.5; err = 1.0; needsExact = true;
            } else {
                int maxExp = TerrainProfile.BinaryExponent(maxAbs);
                bool underflowRisk = false;
                if (maxExp > 0) {
                    double threshold = TerrainProfile.ScalePow2(MinNormal, maxExp);
                    underflowRisk = WouldUnderflowShift(ac, threshold) ||
                                    WouldUnderflowShift(bc, threshold) ||
                                    WouldUnderflowShift(vc, threshold);
                }
                if (underflowRisk) {
                    approx = 0.5; err = 1.0; needsExact = true;
                } else {
                    int shift = -maxExp;
                    double aS = TerrainProfile.ScalePow2(ac, shift);
                    double bS = TerrainProfile.ScalePow2(bc, shift);
                    double vS = TerrainProfile.ScalePow2(vc, shift);
                    double num = vS - aS;
                    double den = bS - aS;
                    double magNum = Math.Abs(vS) + Math.Abs(aS);
                    double magDen = Math.Abs(bS) + Math.Abs(aS);
                    approx = num / den;
                    bool ok = TerrainContours.IsFinite(approx) &&
                              Math.Abs(den) > MinNormal * 1e16 &&
                              Math.Abs(num) > 0.0;
                    if (!ok) {
                        approx = 0.5; err = 1.0; needsExact = true;
                    } else {
                        double errNum = 2.0 * EpsUnit * magNum;
                        double errDen = 2.0 * EpsUnit * magDen;
                        double absNum = Math.Abs(num);
                        double absDen = Math.Abs(den);
                        if (errDen >= 0.25 * absDen) {
                            approx = 0.5; err = 1.0; needsExact = true;
                        } else {
                            err = 2.0 * (errNum / absDen + Math.Abs(approx) * errDen / absDen) + 4.0 * EpsUnit;
                            needsExact = (errNum > 2.842170943040401e-14 * absNum) ||
                                         (errDen > 2.842170943040401e-14 * absDen);
                        }
                    }
                }
            }

            return new CurtainParam {
                Kind = 2,
                P0 = V,
                Approx = approx,
                Err = err,
                NeedsExact = needsExact
            };
        }

        // Exact classification of crossing of edge (vA, vB) (strictly opposite sides of AB) against panel [0, 1].
        static void ClassifyAndBuildEdgeCrossing(
            Vector3d vA, int sA, Vector3d vB, int sB,
            Vector2d A, Vector2d B,
            out int bucket, out CurtainParam param, out CurtainHeight height,
            ref long exactFallbacks)
        {
            // Canonicalize edge orientation by (u, v, h) so adjacent triangles execute identical math.
            if (CompareUVH(vA, vB) > 0) {
                Vector3d tv = vA; vA = vB; vB = tv;
                int ts = sA; sA = sB; sB = ts;
            }

            Vector2d p0 = new Vector2d(vA.x, vA.y);
            Vector2d p1 = new Vector2d(vB.x, vB.y);

            int oA = ExactPredicates.Orient2d(p0, p1, A);
            int oB = ExactPredicates.Orient2d(p0, p1, B);

            if (oA == 0) {
                bucket = BucketZero;
                param = CurtainParam.Zero;
                height = EvaluateCollinearEdgeHeightExact(vA, vB, A);
                return;
            }
            if (oB == 0) {
                bucket = BucketOne;
                param = CurtainParam.One;
                height = EvaluateCollinearEdgeHeightExact(vA, vB, B);
                return;
            }

            if ((oA > 0) == (oB > 0)) {
                // Strictly outside [0, 1]: sign(det(p0,p1,A) - det(p0,p1,B)) == sign(det(A,B,p1) - det(A,B,p0)) == sB.
                bucket = (oA * sB < 0) ? BucketBelow : BucketAbove;
                param = default(CurtainParam);
                height = default(CurtainHeight);
                return;
            }

            // Strictly inside (0, 1): oA and oB have opposite signs, so ComputeOrientRatio applies directly.
            bucket = BucketInside;
            double approx, err;
            bool needsExact;
            ComputeOrientRatioFast(p0, p1, A, B, out approx, out err, out needsExact, ref exactFallbacks);
            param = new CurtainParam {
                Kind = 3,
                P0 = p0,
                P1 = p1,
                Approx = approx,
                Err = err,
                NeedsExact = needsExact
            };
            height = BuildEdgeCrossingHeight(vA, vB, A, B, ref exactFallbacks);
        }

        // Fast double filter (TerrainProfile.ComputeOrientRatio) -> zero-allocation certified DoubleWord -> BigInteger fallback.
        // Pre-normalizes by TerrainProfile.BinaryExponent / ScalePow2 so all stages are bit-identical under 2^k scaling,
        // and bails directly to exact BigInteger if extreme mixed exponents (> 2^1022 spread) would subnormal-round on shift.
        static void ComputeOrientRatioFast(
            Vector2d e0, Vector2d e1, Vector2d p0, Vector2d p1,
            out double approx, out double err, out bool needsExact,
            ref long exactFallbacks)
        {
            double maxAbs = Math.Max(
                Math.Max(Math.Max(Math.Abs(e0.x), Math.Abs(e0.y)), Math.Max(Math.Abs(e1.x), Math.Abs(e1.y))),
                Math.Max(Math.Max(Math.Abs(p0.x), Math.Abs(p0.y)), Math.Max(Math.Abs(p1.x), Math.Abs(p1.y))));
            if (maxAbs == 0.0) {
                approx = 0.5; err = 1.0; needsExact = true;
                exactFallbacks++;
                return;
            }

            int maxExp = TerrainProfile.BinaryExponent(maxAbs);
            if (maxExp > 0) {
                double threshold = TerrainProfile.ScalePow2(MinNormal, maxExp);
                if (WouldUnderflowShift(e0.x, threshold) || WouldUnderflowShift(e0.y, threshold) ||
                    WouldUnderflowShift(e1.x, threshold) || WouldUnderflowShift(e1.y, threshold) ||
                    WouldUnderflowShift(p0.x, threshold) || WouldUnderflowShift(p0.y, threshold) ||
                    WouldUnderflowShift(p1.x, threshold) || WouldUnderflowShift(p1.y, threshold)) {
                    approx = 0.5; err = 1.0; needsExact = true;
                    exactFallbacks++;
                    return;
                }
            }

            TerrainProfile.ComputeOrientRatio(e0, e1, p0, p1, out approx, out err, out needsExact);
            if (!needsExact) return;

            int shift = -maxExp;
            double e0x = TerrainProfile.ScalePow2(e0.x, shift), e0y = TerrainProfile.ScalePow2(e0.y, shift);
            double e1x = TerrainProfile.ScalePow2(e1.x, shift), e1y = TerrainProfile.ScalePow2(e1.y, shift);
            double p0x = TerrainProfile.ScalePow2(p0.x, shift), p0y = TerrainProfile.ScalePow2(p0.y, shift);
            double p1x = TerrainProfile.ScalePow2(p1.x, shift), p1y = TerrainProfile.ScalePow2(p1.y, shift);

            DoubleWord dx = DoubleWord.Diff(e1x, e0x);
            DoubleWord dy = DoubleWord.Diff(e1y, e0y);
            DoubleWord dA = (dx * DoubleWord.Diff(p0y, e0y) - dy * DoubleWord.Diff(p0x, e0x)).Abs;
            DoubleWord dB = (dx * DoubleWord.Diff(p1y, e0y) - dy * DoubleWord.Diff(p1x, e0x)).Abs;
            DoubleWord ratio = DoubleWord.Div(dA, dA + dB);
            if (ratio.IsValid && ratio.Hi >= 0.0 && ratio.Hi <= 1.0) {
                double dwErr = Math.Abs(ratio.Lo) + ratio.Err + EpsUnit;
                if (dwErr <= 8.0 * EpsUnit) {
                    approx = ratio.Hi;
                    err = dwErr;
                    needsExact = false;
                    return;
                }
            }
            exactFallbacks++;
        }

        static CurtainHeight BuildEdgeCrossingHeight(
            Vector3d v0, Vector3d v1, Vector2d A, Vector2d B,
            ref long exactFallbacks)
        {
            if (v0.z == v1.z)
                return CurtainHeight.FromExactDouble(v0.z);

            Vector2d p0 = new Vector2d(v0.x, v0.y);
            Vector2d p1 = new Vector2d(v1.x, v1.y);
            double sApprox, sErr;
            bool sNeedsExact;
            ComputeOrientRatioFast(A, B, p0, p1, out sApprox, out sErr, out sNeedsExact, ref exactFallbacks);

            double s;
            double hErr;
            if (sNeedsExact) {
                BigInteger num, den;
                TerrainProfile.ExactOrientRatio(A, B, p0, p1, out num, out den);
                s = ExactPoint3.ToDouble(num, den, 0);
                sErr = EpsUnit;
            } else {
                s = sApprox;
            }

            double hApprox = TerrainProfile.LerpSafe(v0.z, v1.z, s);
            double maxH = Math.Max(Math.Abs(v0.z), Math.Abs(v1.z));
            double spanH = Math.Abs(v1.z - v0.z);
            if (!TerrainContours.IsFinite(spanH)) spanH = 2.0 * maxH;
            hErr = sErr * spanH + 8.0 * EpsUnit * maxH;
            bool hNeedsExact = !TerrainContours.IsFinite(hApprox) || !TerrainContours.IsFinite(hErr) || maxH < 1e-290;

            return new CurtainHeight {
                Kind = 1,
                V0 = v0,
                V1 = v1,
                Approx = hApprox,
                Err = hErr,
                NeedsExact = hNeedsExact
            };
        }

        // Exact rational height along a canonicalized edge (va, vb) at a collinear plan point P (A or B).
        static CurtainHeight EvaluateCollinearEdgeHeightExact(Vector3d va, Vector3d vb, Vector2d P)
        {
            if (CompareUVH(va, vb) > 0) {
                Vector3d tmp = va; va = vb; vb = tmp;
            }
            if (va.z == vb.z)
                return CurtainHeight.FromExactDouble(va.z);

            Vector2d pa = new Vector2d(va.x, va.y);
            Vector2d pb = new Vector2d(vb.x, vb.y);
            bool useX = TerrainProfile.UseXAxis(pa, pb);
            double ac = useX ? pa.x : pa.y;
            double bc = useX ? pb.x : pb.y;
            double pc = useX ? P.x : P.y;

            int cExp = int.MaxValue;
            TerrainProfile.AccumMinExp(ac, ref cExp);
            TerrainProfile.AccumMinExp(bc, ref cExp);
            TerrainProfile.AccumMinExp(pc, ref cExp);
            if (cExp == int.MaxValue) cExp = 0;

            BigInteger ai = TerrainProfile.ScaledInt(ac, cExp);
            BigInteger bi = TerrainProfile.ScaledInt(bc, cExp);
            BigInteger pi = TerrainProfile.ScaledInt(pc, cExp);
            BigInteger sNum = pi - ai;
            BigInteger sDen = bi - ai;
            if (sDen.Sign < 0) { sNum = -sNum; sDen = -sDen; }

            int hExp = int.MaxValue;
            TerrainProfile.AccumMinExp(va.z, ref hExp);
            TerrainProfile.AccumMinExp(vb.z, ref hExp);
            if (hExp == int.MaxValue) hExp = 0;

            BigInteger h0i = TerrainProfile.ScaledInt(va.z, hExp);
            BigInteger h1i = TerrainProfile.ScaledInt(vb.z, hExp);
            BigInteger hNum = h0i * sDen + (h1i - h0i) * sNum;
            return CurtainHeight.FromExactRational(hNum, sDen, hExp);
        }

        // Exact rational height of non-vertical triangle (v0, v1, v2) above plan point P (A or B).
        // Vertices and shared edges are handled identically across incident triangles (including T-junctions).
        static CurtainHeight EvaluateTriangleHeightAtPointExact(Vector3d v0, Vector3d v1, Vector3d v2, Vector2d P)
        {
            Vector2d p0 = new Vector2d(v0.x, v0.y);
            Vector2d p1 = new Vector2d(v1.x, v1.y);
            Vector2d p2 = new Vector2d(v2.x, v2.y);

            if (P.x == p0.x && P.y == p0.y) return CurtainHeight.FromExactDouble(v0.z);
            if (P.x == p1.x && P.y == p1.y) return CurtainHeight.FromExactDouble(v1.z);
            if (P.x == p2.x && P.y == p2.y) return CurtainHeight.FromExactDouble(v2.z);

            if (v0.z == v1.z && v1.z == v2.z)
                return CurtainHeight.FromExactDouble(v0.z);

            if (ExactPredicates.Orient2d(p0, p1, P) == 0)
                return EvaluateCollinearEdgeHeightExact(v0, v1, P);
            if (ExactPredicates.Orient2d(p1, p2, P) == 0)
                return EvaluateCollinearEdgeHeightExact(v1, v2, P);
            if (ExactPredicates.Orient2d(p2, p0, P) == 0)
                return EvaluateCollinearEdgeHeightExact(v2, v0, P);

            // Exact BigInteger barycentric height: h(P) = (h0 * w0 + h1 * w1 + h2 * w2) / det * 2^hExp.
            int cExp = int.MaxValue;
            TerrainProfile.AccumMinExp(p0.x, ref cExp); TerrainProfile.AccumMinExp(p0.y, ref cExp);
            TerrainProfile.AccumMinExp(p1.x, ref cExp); TerrainProfile.AccumMinExp(p1.y, ref cExp);
            TerrainProfile.AccumMinExp(p2.x, ref cExp); TerrainProfile.AccumMinExp(p2.y, ref cExp);
            TerrainProfile.AccumMinExp(P.x, ref cExp); TerrainProfile.AccumMinExp(P.y, ref cExp);
            if (cExp == int.MaxValue) cExp = 0;

            BigInteger x0 = TerrainProfile.ScaledInt(p0.x, cExp), y0 = TerrainProfile.ScaledInt(p0.y, cExp);
            BigInteger x1 = TerrainProfile.ScaledInt(p1.x, cExp), y1 = TerrainProfile.ScaledInt(p1.y, cExp);
            BigInteger x2 = TerrainProfile.ScaledInt(p2.x, cExp), y2 = TerrainProfile.ScaledInt(p2.y, cExp);
            BigInteger px = TerrainProfile.ScaledInt(P.x, cExp), py = TerrainProfile.ScaledInt(P.y, cExp);

            BigInteger e1x = x1 - x0, e1y = y1 - y0;
            BigInteger e2x = x2 - x0, e2y = y2 - y0;
            BigInteger dpx = px - x0, dpy = py - y0;

            BigInteger det = e1x * e2y - e1y * e2x;
            BigInteger w1 = dpx * e2y - dpy * e2x;
            BigInteger w2 = e1x * dpy - e1y * dpx;
            BigInteger w0 = det - w1 - w2;

            int hExp = int.MaxValue;
            TerrainProfile.AccumMinExp(v0.z, ref hExp);
            TerrainProfile.AccumMinExp(v1.z, ref hExp);
            TerrainProfile.AccumMinExp(v2.z, ref hExp);
            if (hExp == int.MaxValue) hExp = 0;

            BigInteger h0i = TerrainProfile.ScaledInt(v0.z, hExp);
            BigInteger h1i = TerrainProfile.ScaledInt(v1.z, hExp);
            BigInteger h2i = TerrainProfile.ScaledInt(v2.z, hExp);

            BigInteger hNum = h0i * w0 + h1i * w1 + h2i * w2;
            return CurtainHeight.FromExactRational(hNum, det, hExp);
        }

        static int ComparePending(PendingSegment x, PendingSegment y, Vector2d A, Vector2d B)
        {
            int c = CompareParam(x.T0, y.T0, A, B);
            if (c != 0) return c;
            c = CompareParam(x.T1, y.T1, A, B);
            if (c != 0) return c;
            c = CompareHeight(x.H0, y.H0, A, B);
            if (c != 0) return c;
            c = CompareHeight(x.H1, y.H1, A, B);
            if (c != 0) return c;
            c = ((int)x.Kind).CompareTo((int)y.Kind);
            if (c != 0) return c;
            return x.TriangleId.CompareTo(y.TriangleId);
        }

        static int CompareParam(CurtainParam x, CurtainParam y, Vector2d A, Vector2d B)
        {
            if (x.Kind == 0) return y.Kind == 0 ? 0 : -1;
            if (y.Kind == 0) return 1;
            if (x.Kind == 1) return y.Kind == 1 ? 0 : 1;
            if (y.Kind == 1) return -1;

            if (x.Kind == 2 && y.Kind == 2) {
                if (x.P0.x == y.P0.x && x.P0.y == y.P0.y) return 0;
                return ComparePointsAlongLine(x.P0, y.P0, A, B);
            }

            if (x.Kind == 3 && y.Kind == 3 &&
                x.P0.x == y.P0.x && x.P0.y == y.P0.y &&
                x.P1.x == y.P1.x && x.P1.y == y.P1.y)
                return 0;

            double diff = x.Approx - y.Approx;
            double bound = x.Err + y.Err;
            if (TerrainContours.IsFinite(diff) && TerrainContours.IsFinite(bound) && Math.Abs(diff) > bound)
                return diff < 0.0 ? -1 : 1;

            BigInteger xn, xd, yn, yd;
            ExactParamFraction(x, A, B, out xn, out xd);
            ExactParamFraction(y, A, B, out yn, out yd);
            return (xn * yd).CompareTo(yn * xd);
        }

        static void ExactParamFraction(CurtainParam p, Vector2d A, Vector2d B, out BigInteger num, out BigInteger den)
        {
            if (p.Kind == 0) { num = BigInteger.Zero; den = BigInteger.One; return; }
            if (p.Kind == 1) { num = BigInteger.One; den = BigInteger.One; return; }
            if (p.Kind == 4) { num = p.ExactNum; den = p.ExactDen; return; }

            if (p.Kind == 2) {
                bool useX = TerrainProfile.UseXAxis(A, B);
                double ac = useX ? A.x : A.y;
                double bc = useX ? B.x : B.y;
                double vc = useX ? p.P0.x : p.P0.y;
                int minExp = int.MaxValue;
                TerrainProfile.AccumMinExp(ac, ref minExp);
                TerrainProfile.AccumMinExp(bc, ref minExp);
                TerrainProfile.AccumMinExp(vc, ref minExp);
                if (minExp == int.MaxValue) minExp = 0;
                BigInteger ai = TerrainProfile.ScaledInt(ac, minExp);
                BigInteger bi = TerrainProfile.ScaledInt(bc, minExp);
                BigInteger vi = TerrainProfile.ScaledInt(vc, minExp);
                num = vi - ai;
                den = bi - ai;
                if (den.Sign < 0) { num = -num; den = -den; }
                return;
            }

            TerrainProfile.ExactOrientRatio(p.P0, p.P1, A, B, out num, out den);
        }

        static double ResolveDoubleParam(CurtainParam p, Vector2d A, Vector2d B, out bool isExact)
        {
            if (p.Kind == 0) { isExact = true; return 0.0; }
            if (p.Kind == 1) { isExact = true; return 1.0; }
            if (p.Kind == 4) { isExact = true; return p.Approx; }
            if (!p.NeedsExact) { isExact = false; return p.Approx; }
            isExact = true;
            return ResolveExactDoubleParam(p, A, B);
        }

        static double ResolveExactDoubleParam(CurtainParam p, Vector2d A, Vector2d B)
        {
            if (p.Kind == 0) return 0.0;
            if (p.Kind == 1) return 1.0;
            if (p.Kind == 4) return p.Approx;
            BigInteger num, den;
            ExactParamFraction(p, A, B, out num, out den);
            return ExactPoint3.ToDouble(num, den, 0);
        }

        static int CompareHeight(CurtainHeight x, CurtainHeight y, Vector2d A, Vector2d B)
        {
            if (x.Kind == 0 && y.Kind == 0)
                return x.Approx.CompareTo(y.Approx);

            if (x.Kind == 1 && y.Kind == 1 &&
                x.V0 == y.V0 && x.V1 == y.V1)
                return 0;

            if (!x.NeedsExact && !y.NeedsExact) {
                double diff = x.Approx - y.Approx;
                double bound = x.Err + y.Err;
                if (TerrainContours.IsFinite(diff) && Math.Abs(diff) > bound)
                    return diff < 0.0 ? -1 : 1;
            }

            BigInteger xn, xd, yn, yd;
            int xe, ye;
            ExactHeightFraction(x, A, B, out xn, out xd, out xe);
            ExactHeightFraction(y, A, B, out yn, out yd, out ye);

            int sx = xn.Sign;
            int sy = yn.Sign;
            if (sx != sy) return sx.CompareTo(sy);
            if (sx == 0) return 0;

            // Both xe and ye are IEEE-754 double binary exponents in [-1074, 971], so |xe - ye| <= 2045.
            int minExp = xe < ye ? xe : ye;
            BigInteger lhs = (xe > minExp ? (xn << (xe - minExp)) : xn) * yd;
            BigInteger rhs = (ye > minExp ? (yn << (ye - minExp)) : yn) * xd;
            return lhs.CompareTo(rhs);
        }

        static void ExactHeightFraction(
            CurtainHeight h, Vector2d A, Vector2d B,
            out BigInteger num, out BigInteger den, out int exp)
        {
            if (h.Kind == 2) {
                num = h.ExactNum;
                den = h.ExactDen;
                exp = h.ExactExp;
                return;
            }
            if (h.Kind == 0) {
                if (h.Approx == 0.0) {
                    num = BigInteger.Zero; den = BigInteger.One; exp = 0;
                    return;
                }
                int minExp = int.MaxValue;
                TerrainProfile.AccumMinExp(h.Approx, ref minExp);
                num = TerrainProfile.ScaledInt(h.Approx, minExp);
                den = BigInteger.One;
                exp = minExp;
                return;
            }

            // Kind 1: edge crossing along canonicalized (V0, V1) crossing line AB.
            Vector2d p0 = new Vector2d(h.V0.x, h.V0.y);
            Vector2d p1 = new Vector2d(h.V1.x, h.V1.y);
            BigInteger sNum, sDen;
            TerrainProfile.ExactOrientRatio(A, B, p0, p1, out sNum, out sDen);

            int hExp = int.MaxValue;
            TerrainProfile.AccumMinExp(h.V0.z, ref hExp);
            TerrainProfile.AccumMinExp(h.V1.z, ref hExp);
            if (hExp == int.MaxValue) hExp = 0;

            BigInteger h0i = TerrainProfile.ScaledInt(h.V0.z, hExp);
            BigInteger h1i = TerrainProfile.ScaledInt(h.V1.z, hExp);
            num = h0i * sDen + (h1i - h0i) * sNum;
            den = sDen;
            exp = hExp;
        }

        static double ResolveDoubleHeight(CurtainHeight h, Vector2d A, Vector2d B, out bool isExact)
        {
            if (h.Kind == 0 || h.Kind == 2) { isExact = true; return h.Approx; }
            if (!h.NeedsExact) { isExact = false; return h.Approx; }
            isExact = true;
            return ResolveExactDoubleHeight(h, A, B);
        }

        static double ResolveExactDoubleHeight(CurtainHeight h, Vector2d A, Vector2d B)
        {
            if (h.Kind == 0 || h.Kind == 2) return h.Approx;
            BigInteger num, den;
            int exp;
            ExactHeightFraction(h, A, B, out num, out den, out exp);
            return ExactPoint3.ToDouble(num, den, exp);
        }

        // End point e of a panel is record e >> 1, its start (even e) or its end (odd e).
        // Neighbouring triangles describe a shared point differently (vertex, edge crossing, clip), and the fast
        // values of two descriptions differ by rounding. So: all end points are walked in exact order of t, and within
        // one exact t in exact order of h. Points with exactly the same value get one double, exactly rounded unless
        // their descriptions are identical; two different neighbouring values that lie within their error bounds are
        // exactly rounded too, which keeps the doubles in exact order.
        static void UnifyEndpoints(
            List<PendingSegment> records, Vector2d A, Vector2d B,
            double[] t0Dbl, double[] t1Dbl, bool[] t0Exact, bool[] t1Exact,
            double[] h0Dbl, double[] h1Dbl, bool[] h0Exact, bool[] h1Exact)
        {
            int m = records.Count;
            PendingSegment[] recs = records.ToArray(); // end points are read in place, not copied
            var tVal = new double[2 * m];
            var hVal = new double[2 * m];
            var tExact = new bool[2 * m];
            var hExact = new bool[2 * m];
            var ends = new int[m];
            bool endsSorted = true;
            for (int i = 0; i < m; ++i) {
                int s = 2 * i, e = s + 1;
                tVal[s] = t0Dbl[i]; tVal[e] = t1Dbl[i];
                hVal[s] = h0Dbl[i]; hVal[e] = h1Dbl[i];
                tExact[s] = t0Exact[i]; tExact[e] = t1Exact[i];
                hExact[s] = h0Exact[i]; hExact[e] = h1Exact[i];
                ends[i] = e;
                if (i > 0 && endsSorted && CompareParam(recs[i - 1].T1, recs[i].T1, A, B) > 0)
                    endsSorted = false;
            }
            // Records are sorted by T0 already; the ends usually are too.
            if (!endsSorted)
                Array.Sort(ends, (x, y) => CompareParam(recs[x >> 1].T1, recs[y >> 1].T1, A, B));

            var order = new int[2 * m];
            for (int n = 0, si = 0, ei = 0; n < order.Length; ++n) {
                if (ei >= m || (si < m && CompareParam(recs[si].T0, recs[ends[ei] >> 1].T1, A, B) <= 0))
                    order[n] = 2 * si++;
                else
                    order[n] = ends[ei++];
            }

            // Groups of exactly equal t.
            var groupStart = new List<int>(order.Length + 1) { 0 };
            for (int n = 1; n < order.Length; ++n) {
                ref CurtainParam prev = ref ParamOf(recs, order[n - 1]);
                ref CurtainParam cur = ref ParamOf(recs, order[n]);
                if (!SameDescription(prev, cur) && CompareParam(prev, cur, A, B) != 0)
                    groupStart.Add(n);
            }
            int groups = groupStart.Count;
            groupStart.Add(order.Length);

            var exact = new bool[groups];
            var err = new double[groups];
            for (int g = 0; g < groups; ++g) {
                int first = order[groupStart[g]];
                for (int n = groupStart[g]; n < groupStart[g + 1]; ++n) {
                    int e = order[n];
                    if (tExact[e] || !SameDescription(ParamOf(recs, first), ParamOf(recs, e))) exact[g] = true;
                    if (ParamOf(recs, e).Err > err[g]) err[g] = ParamOf(recs, e).Err;
                }
            }
            for (int g = 1; g < groups; ++g) {
                double diff = tVal[order[groupStart[g]]] - tVal[order[groupStart[g - 1]]];
                if (!(diff > err[g] + err[g - 1])) exact[g] = exact[g - 1] = true;
            }

            var heightOrder = new Comparison<int>((x, y) => CompareHeight(HeightOf(recs, x), HeightOf(recs, y), A, B));
            IComparer<int> heightComparer = Comparer<int>.Create(heightOrder);
            for (int g = 0; g < groups; ++g) {
                int lo = groupStart[g], hi = groupStart[g + 1];
                if (exact[g]) {
                    double value = ResolveExactDoubleParam(ParamOf(recs, order[lo]), A, B);
                    for (int n = lo; n < hi; ++n)
                        tVal[order[n]] = value;
                }
                UnifyHeights(order, lo, hi, recs, hVal, hExact, A, B, heightComparer);
            }

            for (int i = 0; i < m; ++i) {
                t0Dbl[i] = tVal[2 * i]; t1Dbl[i] = tVal[2 * i + 1];
                h0Dbl[i] = hVal[2 * i]; h1Dbl[i] = hVal[2 * i + 1];
            }
        }

        // The same for the heights of the end points order[lo, hi), which all have the same exact t.
        static void UnifyHeights(
            int[] order, int lo, int hi, PendingSegment[] recs, double[] hVal, bool[] hExact,
            Vector2d A, Vector2d B, IComparer<int> heightComparer)
        {
            bool allSame = true;
            for (int n = lo + 1; n < hi && allSame; ++n)
                allSame = SameDescription(HeightOf(recs, order[lo]), HeightOf(recs, order[n]));
            if (allSame) return;

            Array.Sort(order, lo, hi - lo, heightComparer);

            int prevStart = -1;
            double prevVal = 0, prevErr = 0;
            bool prevExact = false;
            for (int start = lo; start < hi; ) {
                int first = order[start];
                bool exact = hExact[first];
                double err = HeightOf(recs, first).Err;
                int end = start + 1;
                for (; end < hi; ++end) {
                    ref CurtainHeight prev = ref HeightOf(recs, order[end - 1]);
                    ref CurtainHeight cur = ref HeightOf(recs, order[end]);
                    bool same = SameDescription(prev, cur);
                    if (!same && CompareHeight(prev, cur, A, B) != 0) break;
                    if (!same || hExact[order[end]]) exact = true;
                    if (cur.Err > err) err = cur.Err;
                }
                double val = hVal[first];
                if (prevStart >= 0 && !(val - prevVal > err + prevErr)) {
                    exact = true;
                    if (!prevExact)
                        SetHeights(order, prevStart, start, recs, hVal, A, B);
                }
                if (exact)
                    SetHeights(order, start, end, recs, hVal, A, B);
                prevStart = start;
                prevVal = val;
                prevErr = err;
                prevExact = exact;
                start = end;
            }
        }

        static void SetHeights(
            int[] order, int lo, int hi, PendingSegment[] recs, double[] hVal, Vector2d A, Vector2d B)
        {
            double value = ResolveExactDoubleHeight(HeightOf(recs, order[lo]), A, B);
            for (int n = lo; n < hi; ++n)
                hVal[order[n]] = value;
        }

        static ref CurtainParam ParamOf(PendingSegment[] recs, int e)
        {
            if ((e & 1) == 0) return ref recs[e >> 1].T0;
            return ref recs[e >> 1].T1;
        }

        static ref CurtainHeight HeightOf(PendingSegment[] recs, int e)
        {
            if ((e & 1) == 0) return ref recs[e >> 1].H0;
            return ref recs[e >> 1].H1;
        }

        // Identical descriptions give bit-identical fast values.
        static bool SameDescription(CurtainParam x, CurtainParam y)
        {
            if (x.Kind != y.Kind) return false;
            switch (x.Kind) {
                case 0:
                case 1: return true;
                case 2: return x.P0.x == y.P0.x && x.P0.y == y.P0.y;
                case 3:
                    return x.P0.x == y.P0.x && x.P0.y == y.P0.y && x.P1.x == y.P1.x && x.P1.y == y.P1.y;
                default: return x.ExactNum == y.ExactNum && x.ExactDen == y.ExactDen;
            }
        }

        static bool SameDescription(CurtainHeight x, CurtainHeight y)
        {
            if (x.Kind != y.Kind) return false;
            switch (x.Kind) {
                case 0: return x.Approx == y.Approx;
                case 1: return x.V0 == y.V0 && x.V1 == y.V1;
                default: return x.ExactExp == y.ExactExp && x.ExactNum == y.ExactNum && x.ExactDen == y.ExactDen;
            }
        }

        static double ParamToStation(byte kind, double tDbl, double segStart, double segLen, double segEnd)
        {
            if (kind == 0) return segStart;
            if (kind == 1) return segEnd;
            double st = segStart + tDbl * segLen;
            if (st < segStart) st = segStart;
            else if (st > segEnd) st = segEnd;
            return st;
        }

        static void AppendGap(
            List<PathSectionGap> gaps,
            double start, double end,
            bool prevEndCovered,
            bool startCovered)
        {
            if (gaps.Count > 0 &&
                gaps[gaps.Count - 1].EndStation == start &&
                !prevEndCovered &&
                !startCovered) {
                gaps[gaps.Count - 1] = new PathSectionGap(gaps[gaps.Count - 1].StartStation, end);
            } else {
                gaps.Add(new PathSectionGap(start, end));
            }
        }

        static int CompareUVH(Vector3d a, Vector3d b)
        {
            int c = TerrainProfile.CompareUV(new Vector2d(a.x, a.y), new Vector2d(b.x, b.y));
            return c != 0 ? c : a.z.CompareTo(b.z);
        }

        bool FailGlobal(PathSectionStatus status, string message)
        {
            Status = status;
            Message = message;
            TotalLength = 0.0;
            Results = EmptyResults;
            return false;
        }
    }
}
