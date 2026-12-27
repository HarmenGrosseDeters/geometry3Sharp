using System;
using System.Collections.Generic;
using System.Numerics;
using g3;
using System.Diagnostics.CodeAnalysis;

// PathSection: this file holds the options, Compute(), the prepared mesh and the joining of panel segments. Further parts:
//   PathSection.Panel.cs: intersecting a triangle with the panel of one path segment
//   PathSection.Values.cs: the exact and filtered parameters and heights of points in a panel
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
    [Experimental("G3EXP005")]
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
    [Experimental("G3EXP005")]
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
    [Experimental("G3EXP005")]
    public partial class PathSection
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

        // Position bucket of an exact parameter t relative to [0, 1]: -1 (<0), 0 (==0), 1 ((0,1)), 2 (==1), 3 (>1).
        const int BucketBelow = -1;
        const int BucketZero = 0;
        const int BucketInside = 1;
        const int BucketOne = 2;
        const int BucketAbove = 3;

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
