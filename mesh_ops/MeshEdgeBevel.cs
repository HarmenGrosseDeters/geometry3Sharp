// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#nullable enable
using System;
using System.Collections.Generic;
using System.Threading;
using g3.CoreMathPort;

namespace g3
{
    /// <summary> Cross-section profile for <see cref="MeshEdgeBevel"/>. </summary>
    public enum BevelProfile : byte
    {
        /// <summary> Straight chamfer (forces 1 effective segment). </summary>
        Flat = 0,
        /// <summary> Exact constant-radius rolling-ball circular arc. </summary>
        CircularArc = 1,
        /// <summary> Affine tangent superellipse parameterized by exponent p. </summary>
        SuperEllipse = 2
    }

    /// <summary> Interpretation of the bevel width parameter. </summary>
    public enum BevelWidthMode : byte
    {
        /// <summary> Constant setback distance d = w along each incident face. </summary>
        FaceSlideWidth = 0,
        /// <summary> Rolling-ball radius r = w; setback d = r * cot(psi / 2). </summary>
        RollingBallRadius = 1
    }

    /// <summary> Default triangle group tags written by <see cref="MeshEdgeBevel"/>. </summary>
    public enum BevelFaceGroup : int
    {
        /// <summary> Original untouched and trimmed faces. </summary>
        Original = 0,
        /// <summary> Edge bevel strips. </summary>
        BevelStrip = 1,
        /// <summary> Corner junction patches, pinch caps, and valence-2 bridges. </summary>
        CornerPatch = 2
    }

    /// <summary> Result status returned by <see cref="MeshEdgeBevel.Compute"/>. </summary>
    public enum MeshEdgeBevelStatus : byte
    {
        /// <summary> Verified clean output with zero clamped edges. </summary>
        Success = 0,
        /// <summary> Verified clean output with one or more edges clamped under <c>ClampOverlap = true</c>. </summary>
        SuccessClamped = 1,
        /// <summary> Width hit floor, violated constraints with clamping off, or corner/rail construction failed. </summary>
        RefusedGeometryTooThin = 2,
        /// <summary> Invalid input mesh, options, bowtie vertex, or selected edge ID. </summary>
        InvalidSelection = 3,
        /// <summary> Cleanliness gate, AppendTriangle, group overflow, or work budget failed. </summary>
        NotClean = 4,
        /// <summary> Cancellation token was observed before or during computation. </summary>
        Cancelled = 5
    }

    /// <summary> Options controlling <see cref="MeshEdgeBevel.Compute"/>. </summary>
    public sealed class MeshEdgeBevelOptions
    {
        /// <summary> Positive bevel width in world units (required unless <see cref="EdgeWidths"/> covers all selected edges). </summary>
        public double Width = 0.0;
        /// <summary> Optional per-edge width overrides keyed by input edge ID (keys must be selected edges). </summary>
        public IReadOnlyDictionary<int, double>? EdgeWidths = null;
        /// <summary> Width interpretation (<see cref="BevelWidthMode.FaceSlideWidth"/> or <see cref="BevelWidthMode.RollingBallRadius"/>). </summary>
        public BevelWidthMode WidthMode = BevelWidthMode.FaceSlideWidth;
        /// <summary> Cross-section profile. </summary>
        public BevelProfile Profile = BevelProfile.Flat;
        /// <summary> Number of profile segments (&gt;= 1; <see cref="BevelProfile.Flat"/> forces 1). </summary>
        public int Segments = 1;
        /// <summary> Superellipse exponent p, finite and in [0.5, 16.0]. </summary>
        public double SuperEllipseExponent = 2.0;
        /// <summary> Automatically clamp overlapping bevel widths proportionally instead of refusing. </summary>
        public bool ClampOverlap = true;
        /// <summary> Safety factor alpha strictly in (0, 1) for linear overlap constraints. </summary>
        public double ClampSafetyFactor = 0.95;
        /// <summary> Minimum fraction strictly in (0, 1) of requested width allowed after clamping. </summary>
        public double MinEffectiveWidthRatio = 1e-4;
        /// <summary> Miter extension cap (&gt;= 1.0) relative to max adjacent setback at valence-2 bends. </summary>
        public double MiterLimit = 4.0;
        /// <summary> When true, original triangle groups are kept and bevel/corner groups start at maxG + 1. </summary>
        public bool PreserveOriginalGroups = false;
        /// <summary> Linearly/barycentrically interpolate input vertex UVs onto new bevel vertices. </summary>
        public bool InterpolateUVs = true;
        /// <summary> Linearly/barycentrically interpolate input vertex colors onto new bevel vertices. </summary>
        public bool InterpolateColors = true;
        /// <summary> Compute angle-weighted outward normals (and exact profile normals on smooth interior strip rows). </summary>
        public bool ComputeVertexNormals = true;
        /// <summary> Maximum iterative min-ratio clamping passes (&gt;= 1). </summary>
        public int MaxClampIterations = 32;
        /// <summary> Maximum global 0.5x backoff steps on non-adjacent self-intersection (&gt;= 0). </summary>
        public int MaxGlobalBackoffSteps = 8;
        /// <summary> Deterministic global work-unit budget (&gt;= 1). </summary>
        public long MaxWorkUnits = 2_000_000;
        /// <summary> Reserved for future parallel evaluation; serial execution guarantees determinism. </summary>
        public bool UseParallel = false;
    }

    /// <summary> Result returned by <see cref="MeshEdgeBevel.Compute"/>. </summary>
    public sealed class MeshEdgeBevelResult
    {
        public MeshEdgeBevelStatus Status { get; }
        /// <summary> Clean beveled output mesh on Success or SuccessClamped; null otherwise. </summary>
        public DMesh3? Mesh { get; }
        /// <summary> Canonical ascending input edge IDs selected for beveling. </summary>
        public int[] SelectedEdgeIds { get; }
        /// <summary> Effective world-space widths parallel to <see cref="SelectedEdgeIds"/>. </summary>
        public double[] EffectiveWidths { get; }
        public int ClampedEdgeCount { get; }
        public double MinEffectiveWidth { get; }
        public double MaxEffectiveWidth { get; }
        /// <summary> Group ID assigned to original faces (0, or -1 when PreserveOriginalGroups is true). </summary>
        public int OriginalGroupId { get; }
        /// <summary> Group ID assigned to bevel strips. </summary>
        public int BevelStripGroupId { get; }
        /// <summary> Group ID assigned to corner patches, pinch caps, and bridges. </summary>
        public int CornerPatchGroupId { get; }
        public int CornerCount { get; }
        /// <summary> Number of valence &gt;= 4 or multi-vertex general corner patches built via CDT / QualityMesh2. </summary>
        public int FallbackPatchCount { get; }
        public long GlobalWorkCount { get; }
        public string Reason { get; }
        /// <summary> Empty string on Success/SuccessClamped for both closed and open meshes. </summary>
        public string NotCleanReason { get; }
        public IReadOnlyList<string> Diagnostics { get; }

        internal MeshEdgeBevelResult(
            MeshEdgeBevelStatus status,
            DMesh3? mesh,
            int[] selectedEdgeIds,
            double[] effectiveWidths,
            int clampedEdgeCount,
            double minEffectiveWidth,
            double maxEffectiveWidth,
            int originalGroupId,
            int bevelStripGroupId,
            int cornerPatchGroupId,
            int cornerCount,
            int fallbackPatchCount,
            long globalWorkCount,
            string reason,
            string notCleanReason,
            IReadOnlyList<string> diagnostics)
        {
            Status = status;
            Mesh = mesh;
            SelectedEdgeIds = selectedEdgeIds;
            EffectiveWidths = effectiveWidths;
            ClampedEdgeCount = clampedEdgeCount;
            MinEffectiveWidth = minEffectiveWidth;
            MaxEffectiveWidth = maxEffectiveWidth;
            OriginalGroupId = originalGroupId;
            BevelStripGroupId = bevelStripGroupId;
            CornerPatchGroupId = cornerPatchGroupId;
            CornerCount = cornerCount;
            FallbackPatchCount = fallbackPatchCount;
            GlobalWorkCount = globalWorkCount;
            Reason = reason;
            NotCleanReason = notCleanReason;
            Diagnostics = diagnostics;
        }
    }

    /// <summary>
    /// Topology-aware local edge bevel / chamfer and rolling-ball fillet operator for manifold <see cref="DMesh3"/> meshes.
    /// Does not mutate the input mesh. Operates in an exact power-of-two normalized working frame with
    /// cancellation-free algebraic dihedral ratios and verifies every closed or open output before returning success.
    /// </summary>
    /// <remarks>
    /// Known v1 limits: rejects non-manifold/boundary/coplanar/180-degree selected edges and meshes containing
    /// bowtie vertices; keeps shared vertices watertight (no split face-corner UV/normal wedges); uses serial
    /// deterministic execution.
    /// </remarks>
    public sealed partial class MeshEdgeBevel
    {
        const double MinNormalShift = 8.900295434028806e-308; // 2^-1020
        const double CoplanarNormalTol = 1e-12;
        const double RazorFoldSumTol = 1e-12;
        const double SinGammaMin = 1e-6;
        const double ParallelRailSinTol = 1e-9;
        const double PointMergeRelTol = 1e-9;
        const double SkewRelTol = 1e-9;
        const int MaxAlternatePlanes = 8;

        // Internal test hooks (never modify shipped behavior when null).
        internal Action<string>? StageCheckpointForTests;
        internal Func<DMesh3, Index3i, int, int>? AppendTriangleForTests;

        // Per-Compute state (always reset at start of Compute for safe reuse).
        long globalWorkCount;
        long maxWorkUnits;
        int cornerCount;
        int fallbackPatchCount;
        List<string> diagnostics = new List<string>();
        CancellationToken cancelToken;

        /// <summary>
        /// Computes a beveled copy of <paramref name="mesh"/> along <paramref name="selectedEdges"/>.
        /// Never mutates <paramref name="mesh"/>. Safe to reuse the instance across calls, including after
        /// failures or cancellation.
        /// </summary>
        public MeshEdgeBevelResult Compute(
            DMesh3 mesh,
            IReadOnlyList<int> selectedEdges,
            MeshEdgeBevelOptions options,
            CancellationToken cancellationToken = default(CancellationToken))
        {
            globalWorkCount = 0;
            maxWorkUnits = options != null && options.MaxWorkUnits >= 1 ? options.MaxWorkUnits : 2_000_000;
            cornerCount = 0;
            fallbackPatchCount = 0;
            diagnostics = new List<string>();
            cancelToken = cancellationToken;

            if (cancelToken.IsCancellationRequested)
                return Fail(MeshEdgeBevelStatus.Cancelled, new int[0], "Cancelled before start.");

            // Basic input & option validation.
            if (!ValidateInputsAndOptions(mesh, selectedEdges, options, out int[] sortedEdgeIds, out double[] reqWidthsWorld, out int effectiveSegments, out string err))
                return Fail(MeshEdgeBevelStatus.InvalidSelection, sortedEdgeIds, err);
            MeshEdgeBevelOptions opts = options!;
            DMesh3 inMesh = mesh!;
            options = opts;
            mesh = inMesh;

            if (cancelToken.IsCancellationRequested)
                return Fail(MeshEdgeBevelStatus.Cancelled, sortedEdgeIds, "Cancelled after validation.");

            // Group ID validation and allocation.
            int origGroupId, stripGroupId, cornerGroupId;
            if (!options.PreserveOriginalGroups) {
                origGroupId = (int)BevelFaceGroup.Original;
                stripGroupId = (int)BevelFaceGroup.BevelStrip;
                cornerGroupId = (int)BevelFaceGroup.CornerPatch;
            } else {
                int maxG = -1;
                if (mesh.HasTriangleGroups) {
                    foreach (int tid in mesh.TriangleIndices()) {
                        int g = mesh.GetTriangleGroup(tid);
                        if (g > maxG)
                            maxG = g;
                    }
                }
                if (maxG >= int.MaxValue - 2)
                    return Fail(MeshEdgeBevelStatus.NotClean, sortedEdgeIds, "Original triangle group ID overflow (maxG >= int.MaxValue - 2).");
                origGroupId = -1;
                stripGroupId = maxG + 1;
                cornerGroupId = maxG + 2;
            }

            // Charge baseline input scan (Class A).
            if (!ChargeWork((long)mesh.TriangleCount + mesh.EdgeCount + sortedEdgeIds.Length))
                return Fail(MeshEdgeBevelStatus.NotClean, sortedEdgeIds, "Work budget exceeded (MaxWorkUnits).");

            // Check bowtie vertices across the entire mesh.
            for (int vid = 0; vid < mesh.MaxVertexID; ++vid) {
                if (mesh.IsVertex(vid) && mesh.IsBowtieVertex(vid))
                    return Fail(MeshEdgeBevelStatus.InvalidSelection, sortedEdgeIds, "Input mesh contains bowtie vertex " + vid + ".");
            }

            // Build exact power-of-two working frame from referenced vertices only.
            if (!BuildWorkingFrame(mesh, out WorkingFrame frame, out string frameErr))
                return Fail(MeshEdgeBevelStatus.InvalidSelection, sortedEdgeIds, frameErr);

            // Validate selected edges, orientation, coplanarity, and razor folds.
            bool inputClosed = mesh.IsClosed();
            int inputBoundaryLoopCount = 0;
            if (!inputClosed) {
                var inLoops = new MeshBoundaryLoops(mesh);
                if (inLoops.SpanCount > 0 || inLoops.SawOpenSpans || inLoops.FellBackToSpansOnFailure || inLoops.SawInconsistentOrientation)
                    return Fail(MeshEdgeBevelStatus.InvalidSelection, sortedEdgeIds, "Open input mesh has invalid or inconsistently oriented boundary loops.");
                inputBoundaryLoopCount = inLoops.Count;
            }

            double[] workVertsX = new double[mesh.MaxVertexID];
            double[] workVertsY = new double[mesh.MaxVertexID];
            double[] workVertsZ = new double[mesh.MaxVertexID];
            bool[] usedVert = new bool[mesh.MaxVertexID];
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(tid);
                usedVert[tv.a] = true;
                usedVert[tv.b] = true;
                usedVert[tv.c] = true;
            }
            for (int vid = 0; vid < mesh.MaxVertexID; ++vid) {
                if (!usedVert[vid])
                    continue;
                Vector3d p = mesh.GetVertex(vid);
                workVertsX[vid] = ExactPoint3.ScaleB(p.x - frame.Origin.x, -frame.ScaleExp);
                workVertsY[vid] = ExactPoint3.ScaleB(p.y - frame.Origin.y, -frame.ScaleExp);
                workVertsZ[vid] = ExactPoint3.ScaleB(p.z - frame.Origin.z, -frame.ScaleExp);
            }
            Vector3d[] wPos = new Vector3d[mesh.MaxVertexID];
            for (int vid = 0; vid < mesh.MaxVertexID; ++vid) {
                if (usedVert[vid])
                    wPos[vid] = new Vector3d(workVertsX[vid], workVertsY[vid], workVertsZ[vid]);
            }

            // World-resolution floor (unconditional for maxCoord > 0 && finite).
            double wMinWorld = frame.MaxCoord > 0.0 && MathUtil.IsFinite(frame.MaxCoord)
                ? ExactPoint3.ScaleB(1.0, Pow2Exp(frame.MaxCoord) - 42)
                : 0.0;
            for (int i = 0; i < sortedEdgeIds.Length; ++i) {
                if (reqWidthsWorld[i] < wMinWorld) {
                    return Fail(
                        MeshEdgeBevelStatus.RefusedGeometryTooThin,
                        sortedEdgeIds,
                        "Edge " + sortedEdgeIds[i] + " requested width is below world-resolution floor (1024 * ulp(maxCoord)).");
                }
            }

            double[] reqWidthsWork = new double[sortedEdgeIds.Length];
            for (int i = 0; i < sortedEdgeIds.Length; ++i) {
                double ww = ExactPoint3.ScaleB(reqWidthsWorld[i], -frame.ScaleExp);
                if (!(ww > 0.0) || !MathUtil.IsFinite(ww))
                    return Fail(MeshEdgeBevelStatus.RefusedGeometryTooThin, sortedEdgeIds, "Edge " + sortedEdgeIds[i] + " width overflows or underflows in working frame.");
                reqWidthsWork[i] = ww;
            }

            // Prepare dihedral data for every selected edge.
            var edgeStatus = BuildSelectedEdgeData(
                mesh, wPos, sortedEdgeIds, options, effectiveSegments,
                out SelectedEdgeData[] edgeData, out Dictionary<int, int> eidToSelIndex, out string edgeErr);
            if (edgeStatus != MeshEdgeBevelStatus.Success)
                return Fail(edgeStatus, sortedEdgeIds, edgeErr);

            StageCheckpointForTests?.Invoke("after_edge_data");
            if (cancelToken.IsCancellationRequested)
                return Fail(MeshEdgeBevelStatus.Cancelled, sortedEdgeIds, "Cancelled after edge analysis.");

            // Build coplanar face patches (respecting PreserveOriginalGroups if needed when assigning group).
            CoplanarFaceSet faceSet = BuildCoplanarFaces(mesh, wPos, eidToSelIndex);

            // Build vertex star & sector decomposition for every affected vertex.
            if (!BuildAffectedVertexStars(mesh, wPos, edgeData, eidToSelIndex, faceSet, out VertexStar[] stars, out Dictionary<int, int> vidToStar, out string starErr))
                return Fail(MeshEdgeBevelStatus.InvalidSelection, sortedEdgeIds, starErr);

            // Charge affected vertices and their star triangles (Class A).
            long starWork = 0;
            for (int i = 0; i < stars.Length; ++i)
                starWork += 1 + stars[i].OrderedTris.Length;
            if (!ChargeWork(starWork))
                return Fail(MeshEdgeBevelStatus.NotClean, sortedEdgeIds, "Work budget exceeded (MaxWorkUnits).");

            // Compute width floors per selected edge (in work units).
            double diagWork = frame.WorkBounds.DiagonalLength;
            double wMinWork = wMinWorld > 0.0 ? ExactPoint3.ScaleB(wMinWorld, -frame.ScaleExp) : 0.0;
            double[] floorWidthsWork = new double[edgeData.Length];
            for (int i = 0; i < edgeData.Length; ++i) {
                double areaFloor = (2.0 * effectiveSegments * 1e-12 * diagWork * diagWork) / (edgeData[i].SetbackFactor * edgeData[i].Length);
                double ratioFloor = options.MinEffectiveWidthRatio * reqWidthsWork[i];
                floorWidthsWork[i] = Math.Max(ratioFloor, Math.Max(wMinWork, areaFloor));
                if (reqWidthsWork[i] < floorWidthsWork[i]) {
                    return Fail(
                        MeshEdgeBevelStatus.RefusedGeometryTooThin,
                        sortedEdgeIds,
                        "Edge " + edgeData[i].EdgeId + " width is below minimum floor (MinEffectiveWidthRatio, w_minWorld, or degenerate area floor).");
                }
            }

            // Build exact linear inequality constraints in canonical order.
            var constraintStatus = BuildConstraints(
                mesh, wPos, edgeData, eidToSelIndex, faceSet, stars, vidToStar, options,
                out List<LinearConstraint> constraints, out string constraintErr);
            if (constraintStatus != MeshEdgeBevelStatus.Success)
                return Fail(constraintStatus, sortedEdgeIds, constraintErr);

            // Solve clamping constraints deterministically.
            double[] currentWidthsWork = new double[edgeData.Length];
            Array.Copy(reqWidthsWork, currentWidthsWork, edgeData.Length);

            var clampStatus = SolveClamping(
                mesh, edgeData, stars, vidToStar, wPos, faceSet, options, effectiveSegments,
                reqWidthsWork, floorWidthsWork, currentWidthsWork, constraints, out string clampErr);
            if (clampStatus != MeshEdgeBevelStatus.Success)
                return Fail(clampStatus, sortedEdgeIds, clampErr);

            StageCheckpointForTests?.Invoke("after_clamp");
            if (cancelToken.IsCancellationRequested)
                return Fail(MeshEdgeBevelStatus.Cancelled, sortedEdgeIds, "Cancelled after clamping.");

            // Build and verify loop with optional 0.5x global backoff on non-adjacent self-intersection.
            int maxBackoffs = options.ClampOverlap ? options.MaxGlobalBackoffSteps : 0;
            string lastReason = "";
            string lastNotClean = "";
            MeshEdgeBevelStatus lastFailStatus = MeshEdgeBevelStatus.RefusedGeometryTooThin;

            for (int backoff = 0; backoff <= maxBackoffs; ++backoff) {
                if (cancelToken.IsCancellationRequested)
                    return Fail(MeshEdgeBevelStatus.Cancelled, sortedEdgeIds, "Cancelled during build.");

                // Apply current widths to edgeData.
                bool widthOk = true;
                for (int i = 0; i < edgeData.Length; ++i) {
                    if (currentWidthsWork[i] < floorWidthsWork[i]) {
                        lastFailStatus = MeshEdgeBevelStatus.RefusedGeometryTooThin;
                        lastReason = "Edge " + edgeData[i].EdgeId + " width hit minimum floor after backoff step " + backoff
                            + (lastNotClean.Length > 0 ? " (last verification: " + lastNotClean + ")." : ".");
                        widthOk = false;
                        break;
                    }
                    if (!UpdateEdgeWidth(ref edgeData[i], currentWidthsWork[i], options.WidthMode, out string updErr)) {
                        lastFailStatus = MeshEdgeBevelStatus.RefusedGeometryTooThin;
                        lastReason = updErr;
                        widthOk = false;
                        break;
                    }
                }
                if (!widthOk)
                    break;

                // Build mesh in working frame, unscale to world frame, verify cleanliness.
                int attemptCorners = 0;
                int attemptFallbacks = 0;
                var buildStatus = BuildAttempt(
                    mesh, wPos, frame, faceSet, edgeData, eidToSelIndex, stars, vidToStar,
                    options, effectiveSegments, origGroupId, stripGroupId, cornerGroupId,
                    inputClosed, inputBoundaryLoopCount,
                    out DMesh3? outputMesh, out string reason, out string ncr,
                    ref attemptCorners, ref attemptFallbacks, out bool retryWithBackoff);

                if (buildStatus == MeshEdgeBevelStatus.Cancelled)
                    return Fail(MeshEdgeBevelStatus.Cancelled, sortedEdgeIds, reason);
                if (buildStatus == MeshEdgeBevelStatus.NotClean && !retryWithBackoff)
                    return Fail(MeshEdgeBevelStatus.NotClean, sortedEdgeIds, reason, ncr);

                if (buildStatus == MeshEdgeBevelStatus.Success) {
                    cornerCount = attemptCorners;
                    fallbackPatchCount = attemptFallbacks;

                    double[] effWorld = new double[edgeData.Length];
                    int clampedCount = 0;
                    double minEff = double.PositiveInfinity;
                    double maxEff = 0.0;
                    for (int i = 0; i < edgeData.Length; ++i) {
                        double ew = ExactPoint3.ScaleB(currentWidthsWork[i], frame.ScaleExp);
                        effWorld[i] = ew;
                        if (currentWidthsWork[i] < reqWidthsWork[i])
                            clampedCount++;
                        if (ew < minEff) minEff = ew;
                        if (ew > maxEff) maxEff = ew;
                    }
                    if (clampedCount > 0)
                        diagnostics.Add("clamped " + clampedCount + " edge(s); backoff steps: " + backoff);
                    return new MeshEdgeBevelResult(
                        clampedCount > 0 ? MeshEdgeBevelStatus.SuccessClamped : MeshEdgeBevelStatus.Success,
                        outputMesh,
                        sortedEdgeIds,
                        effWorld,
                        clampedCount,
                        minEff,
                        maxEff,
                        origGroupId,
                        stripGroupId,
                        cornerGroupId,
                        cornerCount,
                        fallbackPatchCount,
                        globalWorkCount,
                        "",
                        "",
                        diagnostics);
                }

                lastFailStatus = buildStatus;
                lastReason = reason;
                lastNotClean = ncr;

                if (!retryWithBackoff || !options.ClampOverlap || backoff == maxBackoffs)
                    break;

                // Global 0.5x backoff (exact power-of-two halving).
                for (int i = 0; i < currentWidthsWork.Length; ++i)
                    currentWidthsWork[i] = ExactPoint3.ScaleB(currentWidthsWork[i], -1);
                diagnostics.Add("backoff step " + (backoff + 1) + ": " + reason);
            }

            return Fail(lastFailStatus, sortedEdgeIds, lastReason, lastNotClean);
        }

        /// <summary>
        /// Returns canonical ascending interior manifold edge IDs whose dihedral bend angle
        /// <c>alpha = 2 * atan2(||nL - nR||, ||nL + nR||)</c> meets or exceeds
        /// <paramref name="minDihedralDeviationDeg"/>.
        /// </summary>
        public static int[] FindSharpEdges(
            DMesh3 mesh,
            double minDihedralDeviationDeg,
            bool skipBoundaryEdges = true)
        {
            if (mesh == null)
                throw new ArgumentNullException(nameof(mesh));
            if (double.IsNaN(minDihedralDeviationDeg) || minDihedralDeviationDeg < 0.0 || minDihedralDeviationDeg > 180.0)
                throw new ArgumentOutOfRangeException(nameof(minDihedralDeviationDeg), "Dihedral deviation must be finite and in [0, 180].");

            double minRad = minDihedralDeviationDeg * (Math.PI / 180.0);
            var sharp = new List<int>();
            int maxEid = mesh.MaxEdgeID;
            for (int eid = 0; eid < maxEid; ++eid) {
                if (!mesh.IsEdge(eid))
                    continue;
                if (mesh.IsBoundaryEdge(eid)) {
                    if (skipBoundaryEdges)
                        continue;
                    throw new InvalidOperationException("Encountered boundary edge " + eid + " with skipBoundaryEdges = false.");
                }
                if (TryComputeEdgeBendAngle(mesh, eid, out double alpha) && alpha >= minRad)
                    sharp.Add(eid);
            }
            return sharp.ToArray();
        }

        /// <summary>
        /// Cancellation-free dihedral bend angle between the two triangles sharing interior edge <paramref name="eid"/>,
        /// evaluated in a per-edge power-of-two scaled local frame.
        /// </summary>
        internal static bool TryComputeEdgeBendAngle(DMesh3 mesh, int eid, out double alpha)
        {
            alpha = 0.0;
            Index2i et = mesh.GetEdgeT(eid);
            if (et.a == DMesh3.InvalidID || et.b == DMesh3.InvalidID)
                return false;
            Index2i ev = mesh.GetEdgeV(eid);
            int a = ev.a, b = ev.b;
            Index3i tv0 = mesh.GetTriangle(et.a);
            Index3i tv1 = mesh.GetTriangle(et.b);
            if (!TryOrientEdgeWithTri(tv0, a, b, out int oa, out int ob, out int c0))
                return false;
            int c1 = OtherVertex(tv1, oa, ob);
            if (c1 == DMesh3.InvalidID)
                return false;

            Vector3d pa = mesh.GetVertex(oa);
            Vector3d pb = mesh.GetVertex(ob);
            Vector3d pc0 = mesh.GetVertex(c0);
            Vector3d pc1 = mesh.GetVertex(c1);
            if (!pa.IsFinite || !pb.IsFinite || !pc0.IsFinite || !pc1.IsFinite)
                return false;

            // Shift by pa and scale edge-local differences by one shared power-of-two exponent.
            Vector3d d1 = pb - pa;
            Vector3d d2 = pc0 - pa;
            Vector3d d3 = pc1 - pa;
            double m = MaxAbsComponent(d1);
            m = Math.Max(m, MaxAbsComponent(d2));
            m = Math.Max(m, MaxAbsComponent(d3));
            if (!(m > 0.0) || !MathUtil.IsFinite(m))
                return false;
            int e = Pow2Exp(m);
            d1 = ScaleVec(d1, -e);
            d2 = ScaleVec(d2, -e);
            d3 = ScaleVec(d3, -e);

            if (!TryUnitCrossScaled(d1, d2, out Vector3d n0))
                return false;
            // tv1 runs ob -> oa -> c1, so outward normal uses (oa - ob) x (c1 - ob) = (-d1) x (d3 - d1) = d3 x d1.
            if (!TryUnitCrossScaled(d3, d1, out Vector3d n1))
                return false;

            Vector3d diff = n0 - n1;
            Vector3d sum = n0 + n1;
            double diffLen = ScaledLength(diff);
            double sumLen = ScaledLength(sum);
            if (!MathUtil.IsFinite(diffLen) || !MathUtil.IsFinite(sumLen))
                return false;
            if (diffLen == 0.0 && sumLen == 0.0)
                return false;
            alpha = 2.0 * CoreMath.Atan2(diffLen, sumLen);
            return MathUtil.IsFinite(alpha);
        }

        bool ChargeWork(long units)
        {
            if (units < 0)
                return false;
            if (units > maxWorkUnits - globalWorkCount) {
                globalWorkCount = maxWorkUnits + 1;
                return false;
            }
            globalWorkCount += units;
            return true;
        }

        MeshEdgeBevelResult Fail(MeshEdgeBevelStatus status, int[] selectedEdgeIds, string reason, string notCleanReason = "")
        {
            return new MeshEdgeBevelResult(
                status,
                null,
                selectedEdgeIds,
                new double[0],
                0,
                0.0,
                0.0,
                -1,
                -1,
                -1,
                cornerCount,
                fallbackPatchCount,
                globalWorkCount,
                reason,
                notCleanReason,
                diagnostics);
        }

        static bool ValidateInputsAndOptions(
            DMesh3? mesh,
            IReadOnlyList<int>? selectedEdges,
            MeshEdgeBevelOptions? options,
            out int[] sortedEdgeIds,
            out double[] reqWidthsWorld,
            out int effectiveSegments,
            out string error)
        {
            sortedEdgeIds = new int[0];
            reqWidthsWorld = new double[0];
            effectiveSegments = 1;
            error = "";

            if (mesh == null) { error = "Input mesh is null."; return false; }
            if (mesh.TriangleCount == 0) { error = "Input mesh is empty."; return false; }
            if (selectedEdges == null || selectedEdges.Count == 0) { error = "No edges selected."; return false; }
            if (options == null) { error = "Options are null."; return false; }

            if (options.WidthMode != BevelWidthMode.FaceSlideWidth && options.WidthMode != BevelWidthMode.RollingBallRadius) {
                error = "Invalid WidthMode.";
                return false;
            }
            if (options.Profile != BevelProfile.Flat && options.Profile != BevelProfile.CircularArc && options.Profile != BevelProfile.SuperEllipse) {
                error = "Invalid Profile.";
                return false;
            }
            if (options.Segments < 1) { error = "Segments must be >= 1."; return false; }
            if (!MathUtil.IsFinite(options.SuperEllipseExponent) || options.SuperEllipseExponent < 0.5 || options.SuperEllipseExponent > 16.0) {
                error = "SuperEllipseExponent must be finite and in [0.5, 16.0].";
                return false;
            }
            if (!MathUtil.IsFinite(options.ClampSafetyFactor) || !(options.ClampSafetyFactor > 0.0 && options.ClampSafetyFactor < 1.0)) {
                error = "ClampSafetyFactor must be finite and strictly in (0, 1).";
                return false;
            }
            if (!MathUtil.IsFinite(options.MinEffectiveWidthRatio) || !(options.MinEffectiveWidthRatio > 0.0 && options.MinEffectiveWidthRatio < 1.0)) {
                error = "MinEffectiveWidthRatio must be finite and strictly in (0, 1).";
                return false;
            }
            if (!MathUtil.IsFinite(options.MiterLimit) || options.MiterLimit < 1.0) {
                error = "MiterLimit must be finite and >= 1.0.";
                return false;
            }
            if (options.MaxClampIterations < 1) { error = "MaxClampIterations must be >= 1."; return false; }
            if (options.MaxGlobalBackoffSteps < 0) { error = "MaxGlobalBackoffSteps must be >= 0."; return false; }
            if (options.MaxWorkUnits < 1) { error = "MaxWorkUnits must be >= 1."; return false; }

            effectiveSegments = options.Profile == BevelProfile.Flat ? 1 : options.Segments;

            // Sort & deduplicate explicit edge IDs in ascending canonical order.
            var sortedList = new List<int>(selectedEdges.Count);
            for (int i = 0; i < selectedEdges.Count; ++i)
                sortedList.Add(selectedEdges[i]);
            sortedList.Sort();
            var dedup = new List<int>(sortedList.Count);
            for (int i = 0; i < sortedList.Count; ++i) {
                int eid = sortedList[i];
                if (i == 0 || eid != sortedList[i - 1])
                    dedup.Add(eid);
            }
            sortedEdgeIds = dedup.ToArray();

            var selectedLookup = new HashSet<int>(sortedEdgeIds);
            for (int i = 0; i < sortedEdgeIds.Length; ++i) {
                int eid = sortedEdgeIds[i];
                if (eid < 0 || eid >= mesh.MaxEdgeID || !mesh.IsEdge(eid)) {
                    error = "Selected edge ID " + eid + " does not exist in mesh.";
                    return false;
                }
                if (mesh.IsBoundaryEdge(eid)) {
                    error = "Selected edge ID " + eid + " is a boundary edge.";
                    return false;
                }
                Index2i et = mesh.GetEdgeT(eid);
                if (et.a == DMesh3.InvalidID || et.b == DMesh3.InvalidID) {
                    error = "Selected edge ID " + eid + " is not an interior manifold edge.";
                    return false;
                }
            }

            if (options.EdgeWidths != null) {
                var ewKeys = new List<int>(options.EdgeWidths.Keys);
                ewKeys.Sort();
                for (int i = 0; i < ewKeys.Count; ++i) {
                    int key = ewKeys[i];
                    double val = options.EdgeWidths[key];
                    if (!selectedLookup.Contains(key)) {
                        error = "EdgeWidths contains unknown or unselected edge ID " + key + ".";
                        return false;
                    }
                    if (!MathUtil.IsFinite(val) || !(val > 0.0)) {
                        error = "EdgeWidths value for edge " + key + " must be finite and > 0.";
                        return false;
                    }
                }
            }

            bool globalWidthValid = MathUtil.IsFinite(options.Width) && options.Width > 0.0;
            reqWidthsWorld = new double[sortedEdgeIds.Length];
            for (int i = 0; i < sortedEdgeIds.Length; ++i) {
                int eid = sortedEdgeIds[i];
                if (options.EdgeWidths != null && options.EdgeWidths.TryGetValue(eid, out double ew)) {
                    reqWidthsWorld[i] = ew;
                } else if (globalWidthValid) {
                    reqWidthsWorld[i] = options.Width;
                } else {
                    error = "Width must be finite and > 0 when EdgeWidths omits selected edge " + eid + ".";
                    return false;
                }
            }
            return true;
        }

        internal struct WorkingFrame
        {
            public Vector3d Origin;
            public int ScaleExp;
            public double MaxCoord;
            public AxisAlignedBox3d WorkBounds;
        }

        static bool BuildWorkingFrame(DMesh3 mesh, out WorkingFrame frame, out string error)
        {
            frame = default(WorkingFrame);
            error = "";

            bool any = false;
            Vector3d min = Vector3d.Zero;
            Vector3d max = Vector3d.Zero;
            double maxCoord = 0.0;
            var usedIds = new List<int>();
            var seen = new bool[mesh.MaxVertexID];

            foreach (int tid in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(tv.a);
                Vector3d b = mesh.GetVertex(tv.b);
                Vector3d c = mesh.GetVertex(tv.c);
                if (!a.IsFinite || !b.IsFinite || !c.IsFinite) {
                    error = "Input mesh contains non-finite vertex coordinates in triangle " + tid + ".";
                    return false;
                }
                if (!seen[tv.a]) { seen[tv.a] = true; usedIds.Add(tv.a); maxCoord = Math.Max(maxCoord, MaxAbsComponent(a)); }
                if (!seen[tv.b]) { seen[tv.b] = true; usedIds.Add(tv.b); maxCoord = Math.Max(maxCoord, MaxAbsComponent(b)); }
                if (!seen[tv.c]) { seen[tv.c] = true; usedIds.Add(tv.c); maxCoord = Math.Max(maxCoord, MaxAbsComponent(c)); }

                // Skip coincident-vertex triangles when expanding bounding box.
                if (a == b || b == c || c == a)
                    continue;
                if (!any) {
                    min = new Vector3d(
                        Math.Min(a.x, Math.Min(b.x, c.x)),
                        Math.Min(a.y, Math.Min(b.y, c.y)),
                        Math.Min(a.z, Math.Min(b.z, c.z)));
                    max = new Vector3d(
                        Math.Max(a.x, Math.Max(b.x, c.x)),
                        Math.Max(a.y, Math.Max(b.y, c.y)),
                        Math.Max(a.z, Math.Max(b.z, c.z)));
                    any = true;
                } else {
                    min.x = Math.Min(min.x, Math.Min(a.x, Math.Min(b.x, c.x)));
                    min.y = Math.Min(min.y, Math.Min(a.y, Math.Min(b.y, c.y)));
                    min.z = Math.Min(min.z, Math.Min(a.z, Math.Min(b.z, c.z)));
                    max.x = Math.Max(max.x, Math.Max(a.x, Math.Max(b.x, c.x)));
                    max.y = Math.Max(max.y, Math.Max(a.y, Math.Max(b.y, c.y)));
                    max.z = Math.Max(max.z, Math.Max(a.z, Math.Max(b.z, c.z)));
                }
            }

            if (!any) {
                error = "Input mesh has no non-coincident triangles.";
                return false;
            }

            // Overflow-safe per-axis extent check.
            bool anySpan = false;
            long maxSpanExp = long.MinValue;
            for (int c = 0; c < 3; ++c) {
                double lo = min[c], hi = max[c];
                double absMax = Math.Max(Math.Abs(lo), Math.Abs(hi));
                if (absMax == 0.0)
                    continue;
                int eAxis = Pow2Exp(absMax);
                double sSpan = ExactPoint3.ScaleB(hi, -eAxis) - ExactPoint3.ScaleB(lo, -eAxis);
                if (!MathUtil.IsFinite(sSpan) || sSpan < 0.0) {
                    error = "Input mesh extent is not finite.";
                    return false;
                }
                if (sSpan > 0.0) {
                    long spanExp = (long)eAxis + Pow2Exp(sSpan);
                    if (!anySpan || spanExp > maxSpanExp) {
                        maxSpanExp = spanExp;
                        anySpan = true;
                    }
                }
            }

            if (!anySpan) {
                error = "Input mesh has zero spatial extent.";
                return false;
            }
            if (maxSpanExp < -900 || maxSpanExp > 900) {
                error = "Input mesh extent exponent " + maxSpanExp + " is outside supported range [-900, 900].";
                return false;
            }

            usedIds.Sort();
            var usedVerts = new Vector3d[usedIds.Count];
            for (int i = 0; i < usedIds.Count; ++i)
                usedVerts[i] = mesh.GetVertex(usedIds[i]);

            Vector3d origin = new Vector3d(
                ExactOriginAxis(usedVerts, 0, min.x, max.x),
                ExactOriginAxis(usedVerts, 1, min.y, max.y),
                ExactOriginAxis(usedVerts, 2, min.z, max.z));

            int scaleExp = (int)maxSpanExp;
            Vector3d wMin = new Vector3d(
                ExactPoint3.ScaleB(min.x - origin.x, -scaleExp),
                ExactPoint3.ScaleB(min.y - origin.y, -scaleExp),
                ExactPoint3.ScaleB(min.z - origin.z, -scaleExp));
            Vector3d wMax = new Vector3d(
                ExactPoint3.ScaleB(max.x - origin.x, -scaleExp),
                ExactPoint3.ScaleB(max.y - origin.y, -scaleExp),
                ExactPoint3.ScaleB(max.z - origin.z, -scaleExp));

            frame = new WorkingFrame {
                Origin = origin,
                ScaleExp = scaleExp,
                MaxCoord = maxCoord,
                WorkBounds = new AxisAlignedBox3d(wMin, wMax)
            };
            return true;
        }

        static double ExactOriginAxis(Vector3d[] verts, int axis, double min, double max)
        {
            double mid = 0.5 * min + 0.5 * max;
            if (!(Math.Abs(mid) >= MinNormalShift) || !MathUtil.IsFinite(mid))
                return 0.0;
            for (int i = 0; i < verts.Length; ++i) {
                double a = verts[i][axis];
                double s = a - mid;
                double bb = s - a;
                double err = (a - (s - bb)) + (-mid - bb);
                if (err != 0.0)
                    return 0.0;
            }
            return mid;
        }

        internal static double MaxAbsComponent(Vector3d v)
        {
            return Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
        }

        internal static Vector3d ScaleVec(Vector3d v, int exp)
        {
            return new Vector3d(
                ExactPoint3.ScaleB(v.x, exp),
                ExactPoint3.ScaleB(v.y, exp),
                ExactPoint3.ScaleB(v.z, exp));
        }

        internal static int Pow2Exp(double v)
        {
            long bits = BitConverter.DoubleToInt64Bits(v);
            int biased = (int)((bits >> 52) & 0x7FFL);
            if (biased != 0)
                return biased - 1023;
            long sbits = BitConverter.DoubleToInt64Bits(v * 18014398509481984.0); // 2^54
            return (int)((sbits >> 52) & 0x7FFL) - 1023 - 54;
        }

        internal static double ScaledLength(Vector3d v)
        {
            double m = MaxAbsComponent(v);
            if (!(m > 0.0) || !MathUtil.IsFinite(m))
                return m == 0.0 ? 0.0 : double.NaN;
            int e = Pow2Exp(m);
            double sx = ExactPoint3.ScaleB(v.x, -e);
            double sy = ExactPoint3.ScaleB(v.y, -e);
            double sz = ExactPoint3.ScaleB(v.z, -e);
            return ExactPoint3.ScaleB(Math.Sqrt(sx * sx + sy * sy + sz * sz), e);
        }

        internal static bool TryNormalizeScaled(Vector3d v, out Vector3d unit, out double len)
        {
            double m = MaxAbsComponent(v);
            if (!(m > 0.0) || !MathUtil.IsFinite(m)) {
                unit = Vector3d.Zero;
                len = 0.0;
                return false;
            }
            int e = Pow2Exp(m);
            double sx = ExactPoint3.ScaleB(v.x, -e);
            double sy = ExactPoint3.ScaleB(v.y, -e);
            double sz = ExactPoint3.ScaleB(v.z, -e);
            double slen = Math.Sqrt(sx * sx + sy * sy + sz * sz);
            if (!(slen > 0.0) || !MathUtil.IsFinite(slen)) {
                unit = Vector3d.Zero;
                len = 0.0;
                return false;
            }
            unit = new Vector3d(sx / slen, sy / slen, sz / slen);
            len = ExactPoint3.ScaleB(slen, e);
            return unit.IsFinite;
        }

        internal static bool TryUnitCrossScaled(Vector3d a, Vector3d b, out Vector3d unit)
        {
            double ma = MaxAbsComponent(a);
            double mb = MaxAbsComponent(b);
            if (!(ma > 0.0) || !(mb > 0.0) || !MathUtil.IsFinite(ma) || !MathUtil.IsFinite(mb)) {
                unit = Vector3d.Zero;
                return false;
            }
            Vector3d sa = ScaleVec(a, -Pow2Exp(ma));
            Vector3d sb = ScaleVec(b, -Pow2Exp(mb));
            Vector3d cr = sa.Cross(sb);
            return TryNormalizeScaled(cr, out unit, out _);
        }

        internal static bool TryOrientEdgeWithTri(Index3i tv, int a, int b, out int oa, out int ob, out int c)
        {
            if (tv.a == a && tv.b == b) { oa = a; ob = b; c = tv.c; return true; }
            if (tv.b == a && tv.c == b) { oa = a; ob = b; c = tv.a; return true; }
            if (tv.c == a && tv.a == b) { oa = a; ob = b; c = tv.b; return true; }
            if (tv.a == b && tv.b == a) { oa = b; ob = a; c = tv.c; return true; }
            if (tv.b == b && tv.c == a) { oa = b; ob = a; c = tv.a; return true; }
            if (tv.c == b && tv.a == a) { oa = b; ob = a; c = tv.b; return true; }
            oa = ob = c = DMesh3.InvalidID;
            return false;
        }

        internal static bool TriHasDirectedEdge(Index3i tv, int a, int b)
        {
            return (tv.a == a && tv.b == b) || (tv.b == a && tv.c == b) || (tv.c == a && tv.a == b);
        }

        internal static int OtherVertex(Index3i tv, int a, int b)
        {
            if (tv.a != a && tv.a != b) return tv.a;
            if (tv.b != a && tv.b != b) return tv.b;
            if (tv.c != a && tv.c != b) return tv.c;
            return DMesh3.InvalidID;
        }

        internal static long EdgeKey(int a, int b)
        {
            return a < b ? (((long)a << 32) | (uint)b) : (((long)b << 32) | (uint)a);
        }

        internal static long DirectedEdgeKey(int a, int b)
        {
            return ((long)a << 32) | (uint)b;
        }
    }
}
