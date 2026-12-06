// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Numerics;
using System.Threading;

namespace g3
{
    /// <summary>
    /// Spatial subdivision strategy for <see cref="PolyhedralCutCellMesher"/>.
    /// </summary>
    public enum PolyhedralCutMode
    {
        /// <summary>Direct B-rep polyhedral cells: one closed cell per bounded connected region of <see cref="ExactMeshPartition"/>, with coplanar faces merged.</summary>
        DirectBRep = 0,
        /// <summary>Exact symbolic uniform grid cut cells along <see cref="PolyhedralCutCellMesher.GridResolution"/> rational planes.</summary>
        UniformGrid = 1,
        /// <summary>Exact symbolic adaptive octree cut cells refining interface/boundary cells with immediate conformal edge splitting.</summary>
        AdaptiveOctree = 2,
        /// <summary>Exact symbolic cut cells along caller-supplied <see cref="PolyhedralCutCellMesher.CustomPlanes"/>.</summary>
        CustomPlanes = 3
    }

    /// <summary>
    /// Execution status of <see cref="PolyhedralCutCellMesher.Compute"/>.
    /// </summary>
    public enum PolyhedralMesherStatus
    {
        /// <summary>Initial status before <see cref="PolyhedralCutCellMesher.Compute"/> has been called.</summary>
        NotComputed = 0,
        /// <summary>Polyhedral cell complex generated successfully.</summary>
        Success = 1,
        /// <summary>Invalid inputs or configuration parameters.</summary>
        InvalidInput = 2,
        /// <summary>Underlying <see cref="ExactMeshPartition"/> failed or produced a non-clean complex.</summary>
        PartitionFailed = 3,
        /// <summary>Operation cancelled via <see cref="PolyhedralCutCellMesher.Cancellation"/>.</summary>
        Cancelled = 4,
        /// <summary>Output polyhedral complex failed exact topological, loop, manifold, or volume-conservation verification.</summary>
        TopologyError = 5,
        /// <summary>Cell count, face count, custom plane count/bit-length, or slice face-visit budget exceeded during slicing.</summary>
        BudgetExceeded = 6
    }

    /// <summary>
    /// Standalone exact symbolic cut-cell polyhedral volumetric mesher built on top of <see cref="ExactMeshPartition"/>.
    /// Converts the conformal multi-material surface complex into closed volumetric polyhedral cells (direct B-rep,
    /// uniform rational grid, adaptive octree, or custom rational planes) using exact canonical <see cref="ExactPoint3"/>
    /// edge-plane intersections and direct planar polygon slicing so adjacent cells always share bit-identical
    /// polygonal faces with zero cap-triangulation mismatch and preserved hollow cavities.
    /// </summary>
    /// <remarks>
    /// Limits: requires closed, clean input solids (or a precomputed <see cref="ExactMeshPartition"/> with
    /// <see cref="ExactMeshPartition.RoundingClean"/> = <c>true</c>); arbitrary cut planes can produce non-convex
    /// polyhedral cells and arbitrarily thin sliver cut cells whose distinct exact rational vertices
    /// (<see cref="PolyhedralMesh3.ExactVertices"/>) round to identical IEEE-754 double coordinates in
    /// <see cref="PolyhedralMesh3.Vertices"/> (reported via <see cref="PolyhedralMeshMetrics.CollidingDoubleVertexCount"/>
    /// and <see cref="PolyhedralMeshMetrics.MinCutCellVolumeRatio"/>). Non-manifold edges between locally separable
    /// lobes of the same material (such as two cubes meeting along a shared edge) are split radially into edge-manifold
    /// cells; a single material region that remains connected around a non-manifold edge (e.g., a self-touching cavity
    /// pinch not split by any cutting plane) cannot be represented as a single edge-manifold FV/VEM cell and is refused
    /// with <see cref="PolyhedralMesherStatus.TopologyError"/>. <see cref="OctreeMaxDepth"/> is capped at 10,
    /// <see cref="GridResolution"/> per axis at 1024 (at most 1,000,000 grid cells), live cells are bounded by
    /// <see cref="MaxCells"/> (default 50,000), live polygonal faces are bounded during slicing by
    /// <see cref="MaxFaces"/> (default 120,000), and all slicing modes (<see cref="PolyhedralCutMode.UniformGrid"/>,
    /// <see cref="PolyhedralCutMode.AdaptiveOctree"/>, and <see cref="PolyhedralCutMode.CustomPlanes"/>) share a
    /// global bit-weighted slice face-visit budget of 2,000,000. <see cref="CustomPlanes"/> additionally enforces a
    /// 4,096 plane-count cap, a 4,096-bit raw numerator/denominator cap checked before grid shifting and bounds
    /// filtering (refusing out-of-bounds planes above 4,096 raw bits), and a 256-bit shifted rational cap on the
    /// mesh's common power-of-two grid (<c>2^ScaleExponent</c>, so the world-space bit limit depends on
    /// <see cref="PolyhedralMesh3.ScaleExponent"/>); exceeding any budget returns
    /// <see cref="PolyhedralMesherStatus.BudgetExceeded"/>.
    /// </remarks>
    public sealed class PolyhedralCutCellMesher
    {
        readonly ExactMeshPartition externalPartition;
        readonly IReadOnlyList<DMesh3> inputs;

        /// <summary>Spatial cutting mode (default <see cref="PolyhedralCutMode.UniformGrid"/>).</summary>
        public PolyhedralCutMode CutMode { get; set; } = PolyhedralCutMode.UniformGrid;

        /// <summary>Grid resolution <c>(Nx, Ny, Nz)</c> when <see cref="CutMode"/> is <see cref="PolyhedralCutMode.UniformGrid"/> (default <c>4x4x4</c>). Slicing is also bounded by the global 2,000,000 face-visit budget.</summary>
        public Index3i GridResolution { get; set; } = new Index3i(4, 4, 4);

        /// <summary>Minimum uniform octree refinement depth when <see cref="CutMode"/> is <see cref="PolyhedralCutMode.AdaptiveOctree"/> (default <c>1</c>).</summary>
        public int OctreeMinDepth { get; set; } = 1;

        /// <summary>Maximum adaptive octree refinement depth on interface/boundary cells (default <c>3</c>). Slicing is also bounded by the global 2,000,000 face-visit budget.</summary>
        public int OctreeMaxDepth { get; set; } = 3;

        /// <summary>
        /// Exact rational cutting planes used when <see cref="CutMode"/> is <see cref="PolyhedralCutMode.CustomPlanes"/>.
        /// Each plane's raw numerator and denominator are first checked against a 4,096-bit cap before grid shifting
        /// and bounds filtering (planes above 4,096 raw bits are refused even if outside the mesh bounds). Within that
        /// cap, duplicate planes and planes on or outside the exact mesh bounds are skipped; passing more than 4,096
        /// planes, an in-bounds plane whose coordinate shifted to the mesh's working grid (<c>2^ScaleExponent</c>)
        /// exceeds 256 bits (which depends on <see cref="PolyhedralMesh3.ScaleExponent"/>), or exceeding the global
        /// 2,000,000 bit-weighted slice face-visit budget aborts cleanly with
        /// <see cref="PolyhedralMesherStatus.BudgetExceeded"/>.
        /// </summary>
        public IReadOnlyList<RationalPlane> CustomPlanes { get; set; }

        /// <summary>
        /// Maximum number of live polyhedral cells permitted during slicing and finalization (default <c>50,000</c>; must be at least <c>1</c>).
        /// Exceeding this budget aborts cleanly with <see cref="PolyhedralMesherStatus.BudgetExceeded"/>.
        /// </summary>
        public int MaxCells { get; set; } = 50000;

        /// <summary>
        /// Maximum number of live polygonal faces permitted during slicing (default <c>120,000</c>; must be at least <c>1</c>).
        /// Checked incrementally inside face splitting and cap emission so curved high-triangle inputs cannot run unbudgeted;
        /// exceeding this budget aborts cleanly with <see cref="PolyhedralMesherStatus.BudgetExceeded"/>.
        /// </summary>
        public int MaxFaces { get; set; } = 120000;

        /// <summary>Maximum number of entries accepted in <see cref="CustomPlanes"/> before returning <see cref="PolyhedralMesherStatus.BudgetExceeded"/>.</summary>
        internal const int MaxCustomPlanes = 4096;

        /// <summary>Maximum allowed bit length of numerator or denominator of a custom plane after shifting to the working grid.</summary>
        internal const int MaxCustomPlaneBits = 256;

        /// <summary>Maximum raw bit length of an untrusted custom plane numerator or denominator before grid shifting.</summary>
        internal const int MaxRawCustomPlaneBits = 4096;

        /// <summary>Default global cap on total bit-weighted face visits across all slicing modes before returning <see cref="PolyhedralMesherStatus.BudgetExceeded"/>.</summary>
        internal const long DefaultMaxSliceFaceVisits = 2_000_000L;

        /// <summary>(Tests) Optional override for the slice face-visit cap (&gt; 0 to override <see cref="DefaultMaxSliceFaceVisits"/>).</summary>
        internal long MaxSliceFaceVisitsForTest;

        /// <summary>When true (default), merges coplanar polygons sharing the same cell pair and exact supporting plane.</summary>
        public bool MergeCoplanarFaces { get; set; } = true;

        /// <summary>Material rule forwarded to <see cref="ExactMeshPartition"/> when constructed from input meshes.</summary>
        public PartitionMaterialRule Rule { get; set; } = PartitionMaterialRule.LowestIndexWins;

        /// <summary>Custom material callback forwarded to <see cref="ExactMeshPartition"/> when <see cref="Rule"/> is <see cref="PartitionMaterialRule.Custom"/>.</summary>
        public Func<int[], int> MaterialOf { get; set; }

        /// <summary>Input orientation handling forwarded to <see cref="ExactMeshPartition"/>.</summary>
        public ExactMeshBoolean.OrientationModes Orientation { get; set; } = ExactMeshBoolean.OrientationModes.Refuse;

        /// <summary>Forwarded to <see cref="ExactMeshPartition.SafeRounding"/> when constructed from input meshes (default true).</summary>
        public bool SafeRounding { get; set; } = true;

        /// <summary>Forwarded to <see cref="ExactMeshPartition.StrictRounding"/> when constructed from input meshes (default true).</summary>
        public bool StrictRounding { get; set; } = true;

        /// <summary>Forwarded to <see cref="ExactMeshPartition.AbsorbThinCells"/> when constructed from input meshes (default true).</summary>
        public bool AbsorbThinCells { get; set; } = true;

        /// <summary>Optional cancellation token.</summary>
        public CancellationToken Cancellation { get; set; }

        /// <summary>(Tests) Optional post-finalize hook to inject a corrupted mesh or trigger late cancellation before the final verification gate.</summary>
        internal Func<PolyhedralMesh3, PolyhedralMesh3> PostFinalizeHookForTest;

        /// <summary>Execution status of the last <see cref="Compute"/> call.</summary>
        public PolyhedralMesherStatus Status { get; private set; } = PolyhedralMesherStatus.NotComputed;

        /// <summary>Diagnostic error message when <see cref="Status"/> is not <see cref="PolyhedralMesherStatus.Success"/>.</summary>
        public string Error { get; private set; }

        /// <summary>The <see cref="ExactMeshPartition"/> used by the last <see cref="Compute"/> call.</summary>
        public ExactMeshPartition Partition { get; private set; }

        /// <summary>Generated closed polyhedral cell complex (null on failure).</summary>
        public PolyhedralMesh3 Result { get; private set; }

        /// <summary>Independently audited solver-readiness and volume-conservation metrics (null on failure).</summary>
        public PolyhedralMeshMetrics Metrics { get; private set; }

        /// <summary>Creates a mesher consuming a precomputed or uncomputed <see cref="ExactMeshPartition"/>.</summary>
        public PolyhedralCutCellMesher(ExactMeshPartition partition)
        {
            externalPartition = partition;
        }

        /// <summary>Creates a mesher from a list of closed solid meshes (runs <see cref="ExactMeshPartition"/> internally).</summary>
        public PolyhedralCutCellMesher(IReadOnlyList<DMesh3> inputs)
        {
            if (inputs != null) {
                var list = new List<DMesh3>(inputs.Count);
                for (int i = 0; i < inputs.Count; ++i)
                    list.Add(inputs[i]);
                this.inputs = list;
            }
        }

        /// <summary>Runs the exact symbolic polyhedral cut-cell mesher and populates <see cref="Result"/> and <see cref="Metrics"/>.</summary>
        /// <returns>True iff <see cref="Status"/> is <see cref="PolyhedralMesherStatus.Success"/>.</returns>
        public bool Compute()
        {
            var sw = Stopwatch.StartNew();
            ResetState();

            if (!ValidateConfig(out string cfgErr))
                return Fail(PolyhedralMesherStatus.InvalidInput, cfgErr);

            if (Cancellation.IsCancellationRequested)
                return Fail(PolyhedralMesherStatus.Cancelled, "operation was cancelled");

            ExactMeshPartition part = externalPartition;
            if (part == null) {
                part = new ExactMeshPartition(inputs) {
                    Rule = Rule,
                    MaterialOf = Rule == PartitionMaterialRule.Custom ? MaterialOf : null,
                    Orientation = Orientation,
                    SafeRounding = SafeRounding,
                    StrictRounding = StrictRounding,
                    AbsorbThinCells = AbsorbThinCells,
                    SimplifyFlatRegions = true,
                    Cancellation = Cancellation
                };
                if (!part.Compute()) {
                    Partition = part;
                    if (part.Status == PartitionStatus.Cancelled)
                        return Fail(PolyhedralMesherStatus.Cancelled, part.Error ?? "partition cancelled");
                    return Fail(PolyhedralMesherStatus.PartitionFailed, part.Error ?? "ExactMeshPartition failed.");
                }
            } else if (part.Status == PartitionStatus.NotComputed) {
                // Do not leave a side effect on caller-supplied partition.Cancellation.
                CancellationToken prevCancel = part.Cancellation;
                bool partOk;
                try {
                    part.Cancellation = Cancellation;
                    partOk = part.Compute();
                } finally {
                    part.Cancellation = prevCancel;
                }
                if (!partOk) {
                    Partition = part;
                    if (part.Status == PartitionStatus.Cancelled)
                        return Fail(PolyhedralMesherStatus.Cancelled, part.Error ?? "partition cancelled");
                    return Fail(PolyhedralMesherStatus.PartitionFailed, part.Error ?? "ExactMeshPartition failed.");
                }
            } else if (part.Status != PartitionStatus.Success) {
                Partition = part;
                return Fail(PolyhedralMesherStatus.PartitionFailed,
                    part.Error ?? "Precomputed ExactMeshPartition is not in Success state.");
            }

            Partition = part;
            if (!part.RoundingClean) {
                return Fail(PolyhedralMesherStatus.PartitionFailed,
                    "ExactMeshPartition did not produce a clean conformal complex (RoundingClean == false)");
            }
            if (part.Complex == null || part.Complex.TriangleCount == 0) {
                Result = new PolyhedralMesh3(0, new ExactPoint3[0], new Vector3d[0], new PolyhedralFace[0], new PolyhedralCell[0]);
                Metrics = Result.ComputeMetrics(part.ExactMaterialVolumes, null);
                sw.Stop();
                double emptyMs = sw.Elapsed.TotalMilliseconds;
                Metrics.WallMs = emptyMs > 0.0 ? emptyMs : 0.0;
                Status = PolyhedralMesherStatus.Success;
                return true;
            }

            if (Cancellation.IsCancellationRequested)
                return Fail(PolyhedralMesherStatus.Cancelled, "operation was cancelled");

            // 1. Initialize exact rational state from ExactMeshPartition.Complex on a common power-of-two integer grid.
            SliceState state = InitFromPartition(part, out string initError);
            if (state == null)
                return Fail(PolyhedralMesherStatus.PartitionFailed, initError ?? "Failed to initialize exact state from partition complex");
            if (state.LiveFaceCount == 0) {
                Result = new PolyhedralMesh3(state.ScaleExponent, new ExactPoint3[0], new Vector3d[0], new PolyhedralFace[0], new PolyhedralCell[0]);
                Metrics = Result.ComputeMetrics(part.ExactMaterialVolumes, null);
                sw.Stop();
                double zeroFaceMs = sw.Elapsed.TotalMilliseconds;
                Metrics.WallMs = zeroFaceMs > 0.0 ? zeroFaceMs : 0.0;
                Status = PolyhedralMesherStatus.Success;
                return true;
            }
            if (state.CellMaterials.Count > MaxCells) {
                return Fail(PolyhedralMesherStatus.BudgetExceeded,
                    "Initial partition cell count exceeds MaxCells.");
            }
            state.MaxFaces = MaxFaces;
            state.MaxSliceFaceVisits = MaxSliceFaceVisitsForTest > 0 ? MaxSliceFaceVisitsForTest : DefaultMaxSliceFaceVisits;
            if (state.LiveFaceCount > MaxFaces) {
                return Fail(PolyhedralMesherStatus.BudgetExceeded,
                    "Initial partition face count exceeds MaxFaces.");
            }
            if (CutMode == PolyhedralCutMode.CustomPlanes && CustomPlanes != null && CustomPlanes.Count > MaxCustomPlanes) {
                return Fail(PolyhedralMesherStatus.BudgetExceeded,
                    "CustomPlanes count exceeds maximum allowed planes (4096).");
            }

            // Record exact per-material 6*V on the shifted 2^e grid before any slicing for exact conservation audit.
            Dictionary<int, ExactRational> initialMatVol6 = ComputeInitialMaterialVol6(state, out List<int> initialMatIds);

            if (MergeCoplanarFaces)
                MergeCoplanarWorkFaces(state);

            ExactBox3 rootBox = ComputeExactBounds(state.ExactVertices);
            double? gridCellVol = null;

            // 2. Apply exact symbolic plane slicing according to CutMode using local CellToFaces / EdgeToFaces indexing.
            if (CutMode == PolyhedralCutMode.UniformGrid) {
                int nx = GridResolution.a, ny = GridResolution.b, nz = GridResolution.c;
                gridCellVol = ComputeUniformGridCellVolume(rootBox, nx, ny, nz, state.ScaleExponent);

                if (!SliceUniformAxisSweep(state, 0, rootBox.MinX, rootBox.MaxX, nx, MaxCells, out PolyhedralMesherStatus sweepStatus, out string sweepErr))
                    return Fail(sweepStatus, sweepErr);
                if (!SliceUniformAxisSweep(state, 1, rootBox.MinY, rootBox.MaxY, ny, MaxCells, out sweepStatus, out sweepErr))
                    return Fail(sweepStatus, sweepErr);
                if (!SliceUniformAxisSweep(state, 2, rootBox.MinZ, rootBox.MaxZ, nz, MaxCells, out sweepStatus, out sweepErr))
                    return Fail(sweepStatus, sweepErr);
            } else if (CutMode == PolyhedralCutMode.AdaptiveOctree) {
                int div = 1 << OctreeMaxDepth;
                gridCellVol = ComputeUniformGridCellVolume(rootBox, div, div, div, state.ScaleExponent);

                var cellBoxes = new Dictionary<int, ExactBox3>();
                for (int cid = 1; cid < state.NextCellId; ++cid) {
                    if (state.CellMaterials.ContainsKey(cid))
                        cellBoxes[cid] = rootBox;
                }

                for (int depth = 0; depth < OctreeMaxDepth; ++depth) {
                    if (Cancellation.IsCancellationRequested)
                        return Fail(PolyhedralMesherStatus.Cancelled, "operation was cancelled");

                    HashSet<int> ifaceCells = depth < OctreeMinDepth ? null : FindBoundaryOrInterfaceCells(state);
                    var toRefine = new List<int>();
                    for (int cid = 1; cid < state.NextCellId; ++cid) {
                        if (state.CellMaterials.ContainsKey(cid) && (depth < OctreeMinDepth || ifaceCells.Contains(cid)))
                            toRefine.Add(cid);
                    }
                    if (toRefine.Count == 0) break;

                    // Slice level cells axis-by-axis, grouping cells that share the same 1D octant midpoint plane
                    // (at most 2^depth planes per axis instead of up to 8^depth 3D boxes).
                    List<int> levelCells = toRefine;
                    for (int axis = 0; axis < 3; ++axis) {
                        if (Cancellation.IsCancellationRequested)
                            return Fail(PolyhedralMesherStatus.Cancelled, "operation was cancelled");

                        var planeGroups = new Dictionary<ExactRational, List<int>>();
                        var orderedPlanes = new List<ExactRational>();
                        for (int i = 0; i < levelCells.Count; ++i) {
                            int cid = levelCells[i];
                            ExactBox3 b = cellBoxes[cid];
                            ExactRational mid = axis == 0 ? ExactRational.Midpoint(b.MinX, b.MaxX)
                                              : (axis == 1 ? ExactRational.Midpoint(b.MinY, b.MaxY)
                                                           : ExactRational.Midpoint(b.MinZ, b.MaxZ));
                            if (!planeGroups.TryGetValue(mid, out List<int> list)) {
                                list = new List<int>();
                                planeGroups[mid] = list;
                                orderedPlanes.Add(mid);
                            }
                            list.Add(cid);
                        }
                        orderedPlanes.Sort();

                        var nextLevelCells = new List<int>(levelCells.Count * 2);
                        for (int pi = 0; pi < orderedPlanes.Count; ++pi) {
                            if (Cancellation.IsCancellationRequested)
                                return Fail(PolyhedralMesherStatus.Cancelled, "operation was cancelled");

                            ExactRational mid = orderedPlanes[pi];
                            List<int> activeList = planeGroups[mid];
                            var active = new HashSet<int>();
                            for (int k = 0; k < activeList.Count; ++k) active.Add(activeList[k]);

                            Dictionary<int, CellSplit> splits = SliceCellsExact(state, active, activeList, axis, mid.Num, mid.Den, MaxCells, out HashSet<int> hasNeg, out HashSet<int> hasPos, out bool budgetExceeded);
                            if (budgetExceeded) {
                                return Fail(PolyhedralMesherStatus.BudgetExceeded,
                                    state.ExceededMaxSliceFaceVisits ? "AdaptiveOctree exceeded slice face-visit budget."
                                    : (state.ExceededMaxFaces ? "AdaptiveOctree exceeded MaxFaces." : "AdaptiveOctree exceeded MaxCells."));
                            }
                            UpdateChildBoxes(cellBoxes, activeList, splits, hasNeg, hasPos, axis, mid);

                            for (int k = 0; k < activeList.Count; ++k) {
                                int cid = activeList[k];
                                if (splits.TryGetValue(cid, out CellSplit sp)) {
                                    nextLevelCells.Add(sp.NegId);
                                    nextLevelCells.Add(sp.PosId);
                                } else {
                                    nextLevelCells.Add(cid);
                                }
                            }
                        }
                        levelCells = nextLevelCells;
                    }
                }
            } else if (CutMode == PolyhedralCutMode.CustomPlanes) {
                if (CustomPlanes != null) {
                    var seenPlanes = new HashSet<CustomPlaneKey>();
                    // Convert world-space rational planes into the shifted grid 2^ScaleExponent,
                    // skipping duplicates and planes on or outside the exact mesh bounding box.
                    for (int pi = 0; pi < CustomPlanes.Count; ++pi) {
                        if (Cancellation.IsCancellationRequested)
                            return Fail(PolyhedralMesherStatus.Cancelled, "operation was cancelled");
                        RationalPlane rp = CustomPlanes[pi];
                        int rawBits = Math.Max(BigIntegerBitLength(rp.Numerator), BigIntegerBitLength(rp.Denominator));
                        if (rawBits > MaxRawCustomPlaneBits) {
                            return Fail(PolyhedralMesherStatus.BudgetExceeded,
                                "CustomPlanes plane bit length exceeds maximum raw limit (4096).");
                        }
                        ExactRational shifted = WorldRationalToGrid(rp.Numerator, rp.Denominator, state.ScaleExponent);
                        ExactRational boxMin = rp.Axis == 0 ? rootBox.MinX : (rp.Axis == 1 ? rootBox.MinY : rootBox.MinZ);
                        ExactRational boxMax = rp.Axis == 0 ? rootBox.MaxX : (rp.Axis == 1 ? rootBox.MaxY : rootBox.MaxZ);
                        if (shifted.CompareTo(boxMin) <= 0 || shifted.CompareTo(boxMax) >= 0)
                            continue;
                        if (!seenPlanes.Add(new CustomPlaneKey(rp.Axis, shifted)))
                            continue;
                        int shiftedBits = Math.Max(BigIntegerBitLength(shifted.Num), BigIntegerBitLength(shifted.Den));
                        if (shiftedBits > MaxCustomPlaneBits) {
                            return Fail(PolyhedralMesherStatus.BudgetExceeded,
                                "CustomPlanes shifted plane bit length exceeds maximum allowed (256).");
                        }
                        SliceCellsExact(state, null, null, rp.Axis, shifted.Num, shifted.Den, MaxCells, out _, out _, out bool budgetExceeded);
                        if (budgetExceeded) {
                            return Fail(PolyhedralMesherStatus.BudgetExceeded,
                                state.ExceededMaxSliceFaceVisits ? "CustomPlanes slicing exceeded slice face-visit budget."
                                : (state.ExceededMaxFaces ? "CustomPlanes slicing exceeded MaxFaces." : "CustomPlanes slicing exceeded MaxCells."));
                        }
                    }
                }
            }

            if (MergeCoplanarFaces)
                MergeCoplanarWorkFaces(state, rebuildIndices: false);
            else
                state.CompactFaces(rebuildIndices: false);

            // 3. Split disconnected/non-manifold shells, attach inner cavities via exact ray parity, compact and build PolyhedralMesh3.
            PolyhedralMesh3 mesh = FinalizeMesh(state, MaxCells, Cancellation, out PolyhedralMesherStatus finalizeStatus, out string finalizeError);
            if (mesh == null)
                return Fail(finalizeStatus, finalizeError ?? "Failed to assemble closed polyhedral cells");

            if (PostFinalizeHookForTest is object)
                mesh = PostFinalizeHookForTest(mesh);

            PolyhedralMeshMetrics metrics = mesh.ComputeMetricsInternal(part.ExactMaterialVolumes, gridCellVol, Cancellation, out bool metricsCancelled);
            if (metricsCancelled)
                return Fail(PolyhedralMesherStatus.Cancelled, "operation was cancelled");
            metrics.DroppedUnclosedLoopCount = state.DroppedUnclosedLoopCount;
            metrics.DroppedZeroAreaLoopCount = state.DroppedZeroAreaLoopCount;
            metrics.DroppedUnassignedHoleCount = state.DroppedUnassignedHoleCount;
            metrics.SliceFaceVisitCount = state.SliceFaceVisitCount;
            metrics.ConvexCheckEdgeVisitCount = state.ConvexCheckEdgeVisitCount;

            bool allFinite = true;
            for (int i = 0; i < mesh.VertexCount; ++i) {
                Vector3d v = mesh.Vertices[i];
                if (double.IsNaN(v.x) || double.IsInfinity(v.x) ||
                    double.IsNaN(v.y) || double.IsInfinity(v.y) ||
                    double.IsNaN(v.z) || double.IsInfinity(v.z)) {
                    allFinite = false;
                    break;
                }
            }

            // Exact per-cell (independent 2D signed-area x plane-distance + vector-area closure) and per-material 6*V conservation check.
            bool exactVolConserved = VerifyExactMaterialVolumesConserved(initialMatIds, initialMatVol6, mesh, Cancellation, out bool volCancelled, out string volErr);
            if (volCancelled)
                return Fail(PolyhedralMesherStatus.Cancelled, "operation was cancelled");

            sw.Stop();
            double totalMs = sw.Elapsed.TotalMilliseconds;
            metrics.WallMs = totalMs > 0.0 ? totalMs : 0.0;
            if (!allFinite || !metrics.IsFullyConformal || !exactVolConserved) {
                string diagErr;
                if (!allFinite)
                    diagErr = "Output polyhedral mesh contains a non-finite vertex coordinate.";
                else if (metrics.NonManifoldCellEdgeCount > 0)
                    diagErr = "Output polyhedral mesh contains a non-manifold cell edge on a single connected material region that cannot be disconnected by radial pairing.";
                else if (metrics.InvalidFaceLoopCount > 0)
                    diagErr = "Output polyhedral mesh contains an invalid face loop (self-crossing, wrong orientation, or uncontained hole).";
                else if (metrics.HangingNodeCount > 0)
                    diagErr = "Output polyhedral mesh contains a topological hanging node (T-junction).";
                else if (!exactVolConserved)
                    diagErr = volErr;
                else
                    diagErr = "Output polyhedral mesh failed conformity, finiteness, or exact volume verification.";
                return Fail(PolyhedralMesherStatus.TopologyError, diagErr);
            }

            Result = mesh;
            Metrics = metrics;
            Status = PolyhedralMesherStatus.Success;
            return true;
        }

        readonly struct GridSpan
        {
            public readonly int Lo;
            public readonly int Hi;
            public readonly List<int> Cells;
            public GridSpan(int lo, int hi, List<int> cells) { Lo = lo; Hi = hi; Cells = cells; }
        }

        bool SliceUniformAxisSweep(
            SliceState state, int axis, ExactRational minCoord, ExactRational maxCoord, int divs, int maxCells,
            out PolyhedralMesherStatus failStatus, out string failErr)
        {
            failStatus = PolyhedralMesherStatus.Success;
            failErr = null;
            if (divs <= 1) return true;

            var initialCells = new List<int>(state.CellMaterials.Count);
            for (int cid = 1; cid < state.NextCellId; ++cid) {
                if (state.CellMaterials.ContainsKey(cid))
                    initialCells.Add(cid);
            }
            if (initialCells.Count == 0) return true;

            var current = new List<GridSpan>(1);
            current.Add(new GridSpan(0, divs, initialCells));

            while (current.Count > 0) {
                var next = new List<GridSpan>(current.Count * 2);
                for (int si = 0; si < current.Count; ++si) {
                    if (Cancellation.IsCancellationRequested) {
                        failStatus = PolyhedralMesherStatus.Cancelled;
                        failErr = "operation was cancelled";
                        return false;
                    }
                    GridSpan span = current[si];
                    if (span.Hi - span.Lo <= 1 || span.Cells.Count == 0)
                        continue;

                    int mid = span.Lo + ((span.Hi - span.Lo) >> 1);
                    ExactRational planePos = InterpolateExact(minCoord, maxCoord, mid, divs);
                    var activeSet = new HashSet<int>();
                    for (int k = 0; k < span.Cells.Count; ++k) activeSet.Add(span.Cells[k]);

                    Dictionary<int, CellSplit> splits = SliceCellsExact(
                        state, activeSet, span.Cells, axis, planePos.Num, planePos.Den, maxCells,
                        out HashSet<int> hasNeg, out HashSet<int> hasPos, out bool budgetExceeded);
                    if (budgetExceeded) {
                        failStatus = PolyhedralMesherStatus.BudgetExceeded;
                        failErr = state.ExceededMaxSliceFaceVisits ? "UniformGrid exceeded slice face-visit budget."
                            : (state.ExceededMaxFaces ? "UniformGrid exceeded MaxFaces." : "UniformGrid exceeded MaxCells.");
                        return false;
                    }

                    bool needNeg = mid - span.Lo > 1;
                    bool needPos = span.Hi - mid > 1;
                    if (needNeg || needPos) {
                        List<int> negCells = needNeg ? new List<int>(span.Cells.Count) : null;
                        List<int> posCells = needPos ? new List<int>(span.Cells.Count) : null;
                        for (int k = 0; k < span.Cells.Count; ++k) {
                            int cid = span.Cells[k];
                            if (splits.TryGetValue(cid, out CellSplit sp)) {
                                if (negCells != null) negCells.Add(sp.NegId);
                                if (posCells != null) posCells.Add(sp.PosId);
                            } else {
                                if (negCells != null && hasNeg.Contains(cid)) negCells.Add(cid);
                                if (posCells != null && hasPos.Contains(cid)) posCells.Add(cid);
                            }
                        }
                        if (negCells != null && negCells.Count > 0) next.Add(new GridSpan(span.Lo, mid, negCells));
                        if (posCells != null && posCells.Count > 0) next.Add(new GridSpan(mid, span.Hi, posCells));
                    }
                }
                current = next;
            }
            return true;
        }

        void ResetState()
        {
            Status = PolyhedralMesherStatus.NotComputed;
            Error = null;
            Partition = null;
            Result = null;
            Metrics = null;
        }

        bool Fail(PolyhedralMesherStatus status, string message)
        {
            Status = status;
            Error = message;
            Result = null;
            Metrics = null;
            return false;
        }

        bool ValidateConfig(out string error)
        {
            if (externalPartition == null && (inputs == null || inputs.Count == 0)) {
                error = "Either an ExactMeshPartition or at least one input mesh must be supplied";
                return false;
            }
            if (MaxCells < 1) {
                error = "MaxCells must be at least 1";
                return false;
            }
            if (MaxFaces < 1) {
                error = "MaxFaces must be at least 1";
                return false;
            }
            if (CutMode != PolyhedralCutMode.DirectBRep &&
                CutMode != PolyhedralCutMode.UniformGrid &&
                CutMode != PolyhedralCutMode.AdaptiveOctree &&
                CutMode != PolyhedralCutMode.CustomPlanes) {
                error = "CutMode is not a defined PolyhedralCutMode value";
                return false;
            }
            if (CutMode == PolyhedralCutMode.UniformGrid) {
                if (GridResolution.a < 1 || GridResolution.b < 1 || GridResolution.c < 1 ||
                    GridResolution.a > 1024 || GridResolution.b > 1024 || GridResolution.c > 1024 ||
                    (long)GridResolution.a * GridResolution.b * GridResolution.c > 1_000_000L) {
                    error = "GridResolution components must be in [1, 1024] with total grid cells <= 1,000,000";
                    return false;
                }
            } else if (CutMode == PolyhedralCutMode.AdaptiveOctree) {
                if (OctreeMinDepth < 0 || OctreeMaxDepth < OctreeMinDepth || OctreeMaxDepth > 10) {
                    error = "AdaptiveOctree requires 0 <= OctreeMinDepth <= OctreeMaxDepth <= 10";
                    return false;
                }
            } else if (CutMode == PolyhedralCutMode.CustomPlanes && CustomPlanes != null) {
                for (int i = 0; i < CustomPlanes.Count; ++i) {
                    RationalPlane rp = CustomPlanes[i];
                    if (rp.Axis < 0 || rp.Axis > 2) {
                        error = "CustomPlanes entry has invalid Axis (must be 0, 1, or 2)";
                        return false;
                    }
                    if (rp.Denominator.Sign <= 0) {
                        error = "CustomPlanes entry must have Denominator > 0";
                        return false;
                    }
                }
            }
            error = null;
            return true;
        }

        // ---------------------------------------------------------------------------
        // Internal exact symbolic data structures
        // ---------------------------------------------------------------------------

        readonly struct CellSplit
        {
            public readonly int NegId;
            public readonly int PosId;
            public CellSplit(int negId, int posId) { NegId = negId; PosId = posId; }
        }

        readonly struct ExactBox3 : IComparable<ExactBox3>, IEquatable<ExactBox3>
        {
            public readonly ExactRational MinX, MaxX, MinY, MaxY, MinZ, MaxZ;

            public ExactBox3(ExactRational minX, ExactRational maxX, ExactRational minY, ExactRational maxY, ExactRational minZ, ExactRational maxZ)
            {
                MinX = minX; MaxX = maxX; MinY = minY; MaxY = maxY; MinZ = minZ; MaxZ = maxZ;
            }

            public ExactBox3 WithMax(int axis, ExactRational val)
            {
                if (axis == 0) return new ExactBox3(MinX, val, MinY, MaxY, MinZ, MaxZ);
                if (axis == 1) return new ExactBox3(MinX, MaxX, MinY, val, MinZ, MaxZ);
                return new ExactBox3(MinX, MaxX, MinY, MaxY, MinZ, val);
            }

            public ExactBox3 WithMin(int axis, ExactRational val)
            {
                if (axis == 0) return new ExactBox3(val, MaxX, MinY, MaxY, MinZ, MaxZ);
                if (axis == 1) return new ExactBox3(MinX, MaxX, val, MaxY, MinZ, MaxZ);
                return new ExactBox3(MinX, MaxX, MinY, MaxY, val, MaxZ);
            }

            public int CompareTo(ExactBox3 o)
            {
                int c = MinX.CompareTo(o.MinX); if (c != 0) return c;
                c = MinY.CompareTo(o.MinY); if (c != 0) return c;
                c = MinZ.CompareTo(o.MinZ); if (c != 0) return c;
                c = MaxX.CompareTo(o.MaxX); if (c != 0) return c;
                c = MaxY.CompareTo(o.MaxY); if (c != 0) return c;
                return MaxZ.CompareTo(o.MaxZ);
            }

            public bool Equals(ExactBox3 o)
            {
                return MinX.Equals(o.MinX) && MaxX.Equals(o.MaxX) &&
                       MinY.Equals(o.MinY) && MaxY.Equals(o.MaxY) &&
                       MinZ.Equals(o.MinZ) && MaxZ.Equals(o.MaxZ);
            }

            public override bool Equals(object obj) => obj is ExactBox3 && Equals((ExactBox3)obj);

            public override int GetHashCode()
            {
                unchecked {
                    int h = MinX.GetHashCode();
                    h = h * 31 + MaxX.GetHashCode();
                    h = h * 31 + MinY.GetHashCode();
                    h = h * 31 + MaxY.GetHashCode();
                    h = h * 31 + MinZ.GetHashCode();
                    return h * 31 + MaxZ.GetHashCode();
                }
            }
        }

        sealed class WorkFace
        {
            public int BackCell;     // > 0 (outward normal points away from BackCell)
            public int FrontCell;    // >= 0 (0 = void/exterior)
            public int[] OuterLoop;  // CCW outward from BackCell
            public int[][] HoleLoops;
            public ExactPlaneKey Plane;
        }

        readonly struct EdgeKey : IEquatable<EdgeKey>
        {
            public readonly int A;
            public readonly int B;
            public EdgeKey(int a, int b) { A = a; B = b; }
            public static EdgeKey Undirected(int u, int v) => u < v ? new EdgeKey(u, v) : new EdgeKey(v, u);
            public bool Equals(EdgeKey o) => A == o.A && B == o.B;
            public override bool Equals(object obj) => obj is EdgeKey o && Equals(o);
            public override int GetHashCode()
            {
                unchecked {
                    uint h = (uint)A * 2654435761u + (uint)B * 2246822519u;
                    h ^= h >> 16;
                    return (int)h;
                }
            }
        }

        readonly struct CustomPlaneKey : IEquatable<CustomPlaneKey>
        {
            public readonly int Axis;
            public readonly ExactRational Pos;
            public CustomPlaneKey(int axis, ExactRational pos) { Axis = axis; Pos = pos; }
            public bool Equals(CustomPlaneKey o) => Axis == o.Axis && Pos.Equals(o.Pos);
            public override bool Equals(object obj) => obj is CustomPlaneKey o && Equals(o);
            public override int GetHashCode()
            {
                unchecked { return Axis * 397 ^ Pos.GetHashCode(); }
            }
        }

        sealed class SliceState
        {
            public int ScaleExponent;
            public List<ExactPoint3> ExactVertices = new List<ExactPoint3>();
            public Dictionary<ExactPoint3, int> VertexMap = new Dictionary<ExactPoint3, int>();
            public List<WorkFace> Faces = new List<WorkFace>();
            public Dictionary<int, int> CellMaterials = new Dictionary<int, int>();
            public Dictionary<int, List<int>> CellToFaces = new Dictionary<int, List<int>>();
            public Dictionary<EdgeKey, List<int>> EdgeToFaces = new Dictionary<EdgeKey, List<int>>();
            public int LiveFaceCount;
            public int NextCellId = 1;
            public int MaxFaces;
            public bool ExceededMaxFaces;
            public long MaxSliceFaceVisits;
            public bool ExceededMaxSliceFaceVisits;
            public long SliceFaceVisitCount;
            public long ConvexCheckEdgeVisitCount;
            public int DroppedUnclosedLoopCount;
            public int DroppedZeroAreaLoopCount;
            public int DroppedUnassignedHoleCount;

            public int GetOrAddVertex(ExactPoint3 p)
            {
                if (VertexMap.TryGetValue(p, out int id))
                    return id;
                id = ExactVertices.Count;
                ExactVertices.Add(p);
                VertexMap[p] = id;
                return id;
            }

            static void AddUnique(List<int> list, int val)
            {
                for (int i = 0; i < list.Count; ++i) {
                    if (list[i] == val) return;
                }
                list.Add(val);
            }

            static void SwapRemove(List<int> list, int val)
            {
                for (int i = 0; i < list.Count; ++i) {
                    if (list[i] == val) {
                        int last = list.Count - 1;
                        if (i != last) list[i] = list[last];
                        list.RemoveAt(last);
                        return;
                    }
                }
            }

            void AddCellFace(int cid, int fi)
            {
                if (cid <= 0) return;
                if (!CellToFaces.TryGetValue(cid, out List<int> list)) {
                    list = new List<int>(8);
                    CellToFaces[cid] = list;
                }
                list.Add(fi);
            }

            void RemoveCellFace(int cid, int fi)
            {
                if (cid <= 0) return;
                if (CellToFaces.TryGetValue(cid, out List<int> list)) {
                    SwapRemove(list, fi);
                    if (list.Count == 0) CellToFaces.Remove(cid);
                }
            }

            public void RegisterFaceEdges(int fi)
            {
                WorkFace f = Faces[fi];
                if (f == null) return;
                int loopCount = 1 + f.HoleLoops.Length;
                for (int li = 0; li < loopCount; ++li) {
                    int[] loop = li == 0 ? f.OuterLoop : f.HoleLoops[li - 1];
                    int n = loop.Length;
                    for (int k = 0; k < n; ++k) {
                        EdgeKey ek = EdgeKey.Undirected(loop[k], loop[(k + 1) % n]);
                        if (!EdgeToFaces.TryGetValue(ek, out List<int> list)) {
                            list = new List<int>(4);
                            EdgeToFaces[ek] = list;
                        }
                        AddUnique(list, fi);
                    }
                }
            }

            public void UnregisterFaceEdges(int fi)
            {
                WorkFace f = Faces[fi];
                if (f == null) return;
                int loopCount = 1 + f.HoleLoops.Length;
                for (int li = 0; li < loopCount; ++li) {
                    int[] loop = li == 0 ? f.OuterLoop : f.HoleLoops[li - 1];
                    int n = loop.Length;
                    for (int k = 0; k < n; ++k) {
                        EdgeKey ek = EdgeKey.Undirected(loop[k], loop[(k + 1) % n]);
                        if (EdgeToFaces.TryGetValue(ek, out List<int> list)) {
                            SwapRemove(list, fi);
                            if (list.Count == 0) EdgeToFaces.Remove(ek);
                        }
                    }
                }
            }

            public int AddFace(WorkFace f)
            {
                int fi = Faces.Count;
                Faces.Add(f);
                LiveFaceCount++;
                AddCellFace(f.BackCell, fi);
                AddCellFace(f.FrontCell, fi);
                RegisterFaceEdges(fi);
                return fi;
            }

            public void RemoveFace(int fi)
            {
                WorkFace f = Faces[fi];
                if (f == null) return;
                RemoveCellFace(f.BackCell, fi);
                RemoveCellFace(f.FrontCell, fi);
                UnregisterFaceEdges(fi);
                Faces[fi] = null;
                LiveFaceCount--;
            }

            public void RemapFaceCells(int fi, int newBack, int newFront)
            {
                WorkFace f = Faces[fi];
                if (f == null) return;
                if (f.BackCell != newBack) {
                    RemoveCellFace(f.BackCell, fi);
                    f.BackCell = newBack;
                    AddCellFace(newBack, fi);
                }
                if (f.FrontCell != newFront) {
                    RemoveCellFace(f.FrontCell, fi);
                    f.FrontCell = newFront;
                    AddCellFace(newFront, fi);
                }
            }

            public void ResetFacesAndRebuildIndices(List<WorkFace> compact)
            {
                Faces = compact;
                LiveFaceCount = compact.Count;
                CellToFaces = new Dictionary<int, List<int>>(CellMaterials.Count);
                EdgeToFaces = new Dictionary<EdgeKey, List<int>>();
                for (int fi = 0; fi < Faces.Count; ++fi) {
                    WorkFace f = Faces[fi];
                    AddCellFace(f.BackCell, fi);
                    AddCellFace(f.FrontCell, fi);
                    RegisterFaceEdges(fi);
                }
            }

            public void CompactFaces(bool rebuildIndices = true)
            {
                if (LiveFaceCount == Faces.Count)
                    return;
                var compact = new List<WorkFace>(LiveFaceCount);
                for (int fi = 0; fi < Faces.Count; ++fi) {
                    if (Faces[fi] != null)
                        compact.Add(Faces[fi]);
                }
                if (rebuildIndices) {
                    ResetFacesAndRebuildIndices(compact);
                } else {
                    Faces = compact;
                    LiveFaceCount = compact.Count;
                }
            }
        }

        static Dictionary<int, ExactRational> ComputeInitialMaterialVol6(SliceState st, out List<int> matIds)
        {
            // All initial vertices from InitFromPartition have W == 1, so each triangle contributes an exact BigInteger
            // signed determinant det(a, b, c) = a . (b x c) to BackCell (+det) and FrontCell (-det).
            var sums = new Dictionary<int, BigInteger>();
            var seenMats = new List<int>();
            for (int fi = 0; fi < st.Faces.Count; ++fi) {
                WorkFace f = st.Faces[fi];
                if (f == null) continue;
                ExactPoint3 pa = st.ExactVertices[f.OuterLoop[0]];
                ExactPoint3 pb = st.ExactVertices[f.OuterLoop[1]];
                ExactPoint3 pc = st.ExactVertices[f.OuterLoop[2]];
                BigInteger det = pa.X * (pb.Y * pc.Z - pb.Z * pc.Y)
                               - pa.Y * (pb.X * pc.Z - pb.Z * pc.X)
                               + pa.Z * (pb.X * pc.Y - pb.Y * pc.X);
                if (f.BackCell > 0) {
                    int mat = st.CellMaterials[f.BackCell];
                    if (!sums.TryGetValue(mat, out BigInteger prev))
                        seenMats.Add(mat);
                    sums[mat] = prev + det;
                }
                if (f.FrontCell > 0) {
                    int mat = st.CellMaterials[f.FrontCell];
                    if (!sums.TryGetValue(mat, out BigInteger prev))
                        seenMats.Add(mat);
                    sums[mat] = prev - det;
                }
            }
            seenMats.Sort();
            matIds = new List<int>(seenMats.Count);
            var result = new Dictionary<int, ExactRational>(seenMats.Count);
            for (int i = 0; i < seenMats.Count; ++i) {
                int mat = seenMats[i];
                BigInteger v = sums[mat];
                if (!v.IsZero) {
                    matIds.Add(mat);
                    result[mat] = ExactRational.FromInteger(v);
                }
            }
            return result;
        }

        internal static bool VerifyExactMaterialVolumesConserved(
            List<int> expectedMatIds,
            Dictionary<int, ExactRational> expectedMatVol6,
            PolyhedralMesh3 mesh,
            CancellationToken cancellation,
            out bool cancelled,
            out string error)
        {
            cancelled = false;
            int faceCount = mesh.FaceCount;
            var faceIndepVol6 = new ExactRational[faceCount];
            var faceVecAreaX = new ExactRational[faceCount];
            var faceVecAreaY = new ExactRational[faceCount];
            var faceVecAreaZ = new ExactRational[faceCount];
            IReadOnlyList<ExactPoint3> verts = mesh.ExactVertices;

            // Independent per-face 6*V and 2*A_f computed from exact projected 2D signed area over outer + hole loops:
            //   2*A_f = (S_f / |N_dom|) * (NX, NY, NZ),   6*V_f = (D / |N_dom|) * S_f,
            // where S_f = SignedArea2DExact(OuterLoop) + sum_h SignedArea2DExact(HoleLoops[h]).
            // Completely independent of ComputeFaceVol6Term's 3D Det3 fan; catches per-cell errors even when
            // opposite errors on an internal same-material face cancel in the per-material sum.
            for (int fi = 0; fi < faceCount; ++fi) {
                if ((fi & 255) == 0 && cancellation.IsCancellationRequested) {
                    cancelled = true;
                    error = "operation was cancelled";
                    return false;
                }
                PolyhedralFace pf = mesh.Faces[fi];
                ExactPlaneKey plane = pf.ExactPlane;
                BigInteger domAbs = BigInteger.Abs(plane.NormalComponent(plane.DomAxis));
                if (domAbs.IsZero) {
                    error = "Face has degenerate zero supporting plane normal.";
                    return false;
                }
                PolyhedralMesh3.GetProjectionAxes(plane, out int uAxis, out int vAxis, out int domSign);
                var areaTerms = new List<ExactRational>(1 + pf.HoleLoops.Length);
                areaTerms.Add(PolyhedralMesh3.SignedArea2DExact(verts, pf.OuterLoop, uAxis, vAxis, domSign));
                for (int h = 0; h < pf.HoleLoops.Length; ++h)
                    areaTerms.Add(PolyhedralMesh3.SignedArea2DExact(verts, pf.HoleLoops[h], uAxis, vAxis, domSign));
                ExactRational netArea2 = ExactRational.Sum(areaTerms);
                ExactRational scale = netArea2 * ExactRational.Create(BigInteger.One, domAbs);
                faceIndepVol6[fi] = scale * ExactRational.FromInteger(plane.D);
                faceVecAreaX[fi] = scale * ExactRational.FromInteger(plane.NX);
                faceVecAreaY[fi] = scale * ExactRational.FromInteger(plane.NY);
                faceVecAreaZ[fi] = scale * ExactRational.FromInteger(plane.NZ);
            }

            var actualMatTerms = new Dictionary<int, List<ExactRational>>(expectedMatIds.Count);
            var cellVolTerms = new List<ExactRational>(16);
            var cellAxTerms = new List<ExactRational>(16);
            var cellAyTerms = new List<ExactRational>(16);
            var cellAzTerms = new List<ExactRational>(16);
            for (int ci = 0; ci < mesh.CellCount; ++ci) {
                if ((ci & 255) == 0 && cancellation.IsCancellationRequested) {
                    cancelled = true;
                    error = "operation was cancelled";
                    return false;
                }
                PolyhedralCell c = mesh.Cells[ci];
                cellVolTerms.Clear();
                cellAxTerms.Clear();
                cellAyTerms.Clear();
                cellAzTerms.Clear();
                for (int k = 0; k < c.FaceIds.Length; ++k) {
                    int fi = c.FaceIds[k];
                    bool rev = c.FaceReversed[k];
                    ExactRational fv = faceIndepVol6[fi];
                    if (fv.Sign != 0) cellVolTerms.Add(rev ? (ExactRational.Zero - fv) : fv);
                    ExactRational ax = faceVecAreaX[fi];
                    if (ax.Sign != 0) cellAxTerms.Add(rev ? (ExactRational.Zero - ax) : ax);
                    ExactRational ay = faceVecAreaY[fi];
                    if (ay.Sign != 0) cellAyTerms.Add(rev ? (ExactRational.Zero - ay) : ay);
                    ExactRational az = faceVecAreaZ[fi];
                    if (az.Sign != 0) cellAzTerms.Add(rev ? (ExactRational.Zero - az) : az);
                }
                ExactRational indepVol6 = ExactRational.Sum(cellVolTerms);
                // Defence in depth (K6): FinalizeMesh already rejects zero/negative-volume shells, so c.ExactVol6.Sign <= 0
                // is an invariant backstop alongside the independent per-cell 6*V match.
                if (c.ExactVol6.Sign <= 0 || !indepVol6.Equals(c.ExactVol6)) {
                    error = "Independent exact per-cell 6*V volume mismatch.";
                    return false;
                }
                // Defence in depth (K5): divergence-theorem closure (sum_f 2*A_f == 0) certifies 6*V is invariant under
                // any reference-point shift; an unclosed cell (e.g. a dropped D=0 face) is also caught by NonManifoldCellEdgeCount.
                if (ExactRational.Sum(cellAxTerms).Sign != 0 ||
                    ExactRational.Sum(cellAyTerms).Sign != 0 ||
                    ExactRational.Sum(cellAzTerms).Sign != 0) {
                    error = "Cell boundary failed exact vector-area closure check.";
                    return false;
                }
                if (!actualMatTerms.TryGetValue(c.MaterialId, out List<ExactRational> terms)) {
                    terms = new List<ExactRational>();
                    actualMatTerms[c.MaterialId] = terms;
                }
                terms.Add(c.ExactVol6);
            }
            if (actualMatTerms.Count != expectedMatVol6.Count) {
                error = "Exact material count mismatch after slicing.";
                return false;
            }
            for (int i = 0; i < expectedMatIds.Count; ++i) {
                int matId = expectedMatIds[i];
                if (!actualMatTerms.TryGetValue(matId, out List<ExactRational> terms) ||
                    !ExactRational.Sum(terms).Equals(expectedMatVol6[matId])) {
                    error = "Exact 6*V material volume mismatch after slicing.";
                    return false;
                }
            }
            error = null;
            return true;
        }

        // ---------------------------------------------------------------------------
        // Step 1: Exact initialization from ExactMeshPartition.Complex
        // ---------------------------------------------------------------------------

        internal static PolyhedralMesh3 FinalizePartitionForTest(
            ExactMeshPartition part, int maxCells, CancellationToken cancellation,
            out PolyhedralMesherStatus failStatus, out string error)
        {
            SliceState st = InitFromPartition(part, out error);
            if (st == null) {
                failStatus = PolyhedralMesherStatus.PartitionFailed;
                return null;
            }
            return FinalizeMesh(st, maxCells, cancellation, out failStatus, out error);
        }

        static SliceState InitFromPartition(ExactMeshPartition part, out string error)
        {
            error = null;
            NTMesh3 complex = part.Complex;

            // Collect only vertices referenced by live triangles so unused far vertices cannot shift ScaleExponent or rootBox.
            var usedVertSet = new HashSet<int>();
            var usedVertIds = new List<int>();
            int maxTid = complex.MaxTriangleID;
            for (int tid = 0; tid < maxTid; ++tid) {
                if (!complex.IsTriangle(tid)) continue;
                Index3i t = complex.GetTriangle(tid);
                if (t.a >= 0 && usedVertSet.Add(t.a)) usedVertIds.Add(t.a);
                if (t.b >= 0 && usedVertSet.Add(t.b)) usedVertIds.Add(t.b);
                if (t.c >= 0 && usedVertSet.Add(t.c)) usedVertIds.Add(t.c);
            }
            usedVertIds.Sort();

            // Find minimum binary exponent across all referenced non-zero coordinates so every input vertex becomes an integer (W = 1).
            bool anyNonZero = false;
            int minExp = int.MaxValue;
            for (int i = 0; i < usedVertIds.Count; ++i) {
                int vid = usedVertIds[i];
                Vector3d p = complex.GetVertex(vid);
                if (double.IsNaN(p.x) || double.IsInfinity(p.x) ||
                    double.IsNaN(p.y) || double.IsInfinity(p.y) ||
                    double.IsNaN(p.z) || double.IsInfinity(p.z)) {
                    error = "Partition complex vertex has non-finite coordinate";
                    return null;
                }
                UpdateMinExp(p.x, ref minExp, ref anyNonZero);
                UpdateMinExp(p.y, ref minExp, ref anyNonZero);
                UpdateMinExp(p.z, ref minExp, ref anyNonZero);
            }
            int scaleExp = anyNonZero ? minExp : 0;

            var st = new SliceState { ScaleExponent = scaleExp };
            var vidMap = new Dictionary<int, int>(usedVertIds.Count);

            for (int i = 0; i < usedVertIds.Count; ++i) {
                int vid = usedVertIds[i];
                Vector3d p = complex.GetVertex(vid);
                BigInteger ix = DoubleToGridInt(p.x, scaleExp);
                BigInteger iy = DoubleToGridInt(p.y, scaleExp);
                BigInteger iz = DoubleToGridInt(p.z, scaleExp);
                vidMap[vid] = st.GetOrAddVertex(ExactPoint3.FromInteger(ix, iy, iz));
            }

            int maxMat = 0;
            for (int tid = 0; tid < maxTid; ++tid) {
                if (!complex.IsTriangle(tid)) continue;
                Index3i t = complex.GetTriangle(tid);
                Index2i im = part.InterfaceMaterials[tid];
                int back = im.a, front = im.b;
                if (back > 0) {
                    st.CellMaterials[back] = back;
                    if (back > maxMat) maxMat = back;
                }
                if (front > 0) {
                    st.CellMaterials[front] = front;
                    if (front > maxMat) maxMat = front;
                }

                int a = vidMap[t.a], b = vidMap[t.b], d = vidMap[t.c];
                if (a == b || b == d || d == a) {
                    error = "Partition complex triangle has duplicate vertex index";
                    return null;
                }

                ExactPoint3 pa = st.ExactVertices[a];
                ExactPoint3 pb = st.ExactVertices[b];
                ExactPoint3 pd = st.ExactVertices[d];

                // All initial vertices have W == 1.
                BigInteger ux = pb.X - pa.X, uy = pb.Y - pa.Y, uz = pb.Z - pa.Z;
                BigInteger vx = pd.X - pa.X, vy = pd.Y - pa.Y, vz = pd.Z - pa.Z;
                BigInteger nx = uy * vz - uz * vy;
                BigInteger ny = uz * vx - ux * vz;
                BigInteger nz = ux * vy - uy * vx;
                if (nx.IsZero && ny.IsZero && nz.IsZero) {
                    error = "Partition complex triangle is exactly degenerate";
                    return null;
                }
                BigInteger dist = nx * pa.X + ny * pa.Y + nz * pa.Z;
                ExactPlaneKey plane = ExactPlaneKey.Create(nx, ny, nz, dist);

                st.AddFace(new WorkFace {
                    BackCell = back,
                    FrontCell = front,
                    OuterLoop = new[] { a, b, d },
                    HoleLoops = new int[0][],
                    Plane = plane
                });
            }
            st.NextCellId = maxMat + 1;
            return st;
        }

        static void UpdateMinExp(double v, ref int minExp, ref bool anyNonZero)
        {
            if (v == 0.0) return;
            ExactPoint3.Decompose(v, out BigInteger m, out int e);
            if (!m.IsZero) {
                anyNonZero = true;
                if (e < minExp) minExp = e;
            }
        }

        static BigInteger DoubleToGridInt(double v, int scaleExp)
        {
            if (v == 0.0) return BigInteger.Zero;
            ExactPoint3.Decompose(v, out BigInteger m, out int e);
            if (m.IsZero) return BigInteger.Zero;
            int shift = e - scaleExp;
            return shift >= 0 ? (m << shift) : (m >> (-shift));
        }

        static ExactRational WorldRationalToGrid(BigInteger num, BigInteger den, int scaleExp)
        {
            if (num.IsZero) return ExactRational.Zero;
            if (scaleExp >= 0)
                return ExactRational.Create(num, den << scaleExp);
            return ExactRational.Create(num << (-scaleExp), den);
        }

        internal static int BigIntegerBitLength(BigInteger value)
        {
            if (value.IsZero)
                return 0;
            byte[] bytes = BigInteger.Abs(value).ToByteArray();
            int hi = bytes.Length - 1;
            while (hi > 0 && bytes[hi] == 0)
                hi--;
            int top = 0;
            byte b = bytes[hi];
            while (b != 0) {
                b >>= 1;
                top++;
            }
            return (hi << 3) + top;
        }

        internal static long ComputePlaneVisitWeight(BigInteger planeNum, BigInteger planeDen)
        {
            int bits = Math.Max(BigIntegerBitLength(planeNum), BigIntegerBitLength(planeDen));
            if (bits <= 64)
                return 1L;
            long excess = Math.Min(bits - 64, 65536);
            return 1L + ((excess * excess + 1023L) >> 10);
        }

        static ExactBox3 ComputeExactBounds(List<ExactPoint3> verts)
        {
            ExactRational minX = ExactRational.Create(verts[0].X, verts[0].W);
            ExactRational maxX = minX;
            ExactRational minY = ExactRational.Create(verts[0].Y, verts[0].W);
            ExactRational maxY = minY;
            ExactRational minZ = ExactRational.Create(verts[0].Z, verts[0].W);
            ExactRational maxZ = minZ;

            for (int i = 1; i < verts.Count; ++i) {
                ExactPoint3 p = verts[i];
                ExactRational px = ExactRational.Create(p.X, p.W);
                ExactRational py = ExactRational.Create(p.Y, p.W);
                ExactRational pz = ExactRational.Create(p.Z, p.W);
                if (px.CompareTo(minX) < 0) minX = px;
                if (px.CompareTo(maxX) > 0) maxX = px;
                if (py.CompareTo(minY) < 0) minY = py;
                if (py.CompareTo(maxY) > 0) maxY = py;
                if (pz.CompareTo(minZ) < 0) minZ = pz;
                if (pz.CompareTo(maxZ) > 0) maxZ = pz;
            }
            return new ExactBox3(minX, maxX, minY, maxY, minZ, maxZ);
        }

        static ExactRational InterpolateExact(ExactRational lo, ExactRational hi, int i, int n)
        {
            // ((n - i) * lo + i * hi) / n
            ExactRational span = hi - lo;
            ExactRational frac = ExactRational.Create((BigInteger)i, (BigInteger)n);
            return lo + span * frac;
        }

        static double ComputeUniformGridCellVolume(ExactBox3 rootBox, int nx, int ny, int nz, int scaleExp)
        {
            ExactRational dx = rootBox.MaxX - rootBox.MinX;
            ExactRational dy = rootBox.MaxY - rootBox.MinY;
            ExactRational dz = rootBox.MaxZ - rootBox.MinZ;
            ExactRational vol = dx * dy * dz;
            BigInteger denom = vol.Den * (BigInteger)nx * (BigInteger)ny * (BigInteger)nz;
            return vol.Sign == 0 ? 0.0 : ExactPoint3.ToDouble(vol.Num, denom, 3 * scaleExp);
        }

        // ---------------------------------------------------------------------------
        // Step 2: Exact rational plane slicing on polygonal faces
        // ---------------------------------------------------------------------------

        static long UndirectedEdgeKey(int u, int v)
        {
            int lo = u < v ? u : v;
            int hi = u < v ? v : u;
            return (((long)lo) << 32) | (uint)hi;
        }

        static long DirectedEdgeKey(int u, int v)
        {
            return (((long)u) << 32) | (uint)v;
        }

        static int CompareCoordToPlane(ExactPoint3 p, int axis, BigInteger planeNum, BigInteger planeDen)
        {
            // Compare p[axis]/p.W vs planeNum/planeDen => sign(planeDen * p[axis] - planeNum * p.W).
            return (planeDen * p[axis] - planeNum * p.W).Sign;
        }

        static int CompareCoordsExact(ExactPoint3 a, ExactPoint3 b, int axis)
        {
            return (a[axis] * b.W).CompareTo(b[axis] * a.W);
        }

        static int GetOrCreateEdgeCut(
            SliceState st,
            Dictionary<EdgeKey, int> edgeCut,
            List<EdgeKey> edgeCutKeys,
            int u, int v, int axis,
            BigInteger planeNum, BigInteger planeDen)
        {
            EdgeKey ek = EdgeKey.Undirected(u, v);
            if (edgeCut.TryGetValue(ek, out int mid))
                return mid;

            ExactPoint3 pu = st.ExactVertices[u];
            ExactPoint3 pv = st.ExactVertices[v];
            int su = CompareCoordToPlane(pu, axis, planeNum, planeDen);
            // Canonicalize so lo is strictly Neg (< plane) and hi is strictly Pos (> plane).
            ExactPoint3 pLo = su < 0 ? pu : pv;
            ExactPoint3 pHi = su < 0 ? pv : pu;

            // dLo = planeNum * pLo.W - planeDen * pLo[axis] > 0
            // dHi = planeDen * pHi[axis] - planeNum * pHi.W > 0
            // p_k = (dHi * pLo[k] + dLo * pHi[k]) / (dLo * pHi.W + dHi * pLo.W)
            BigInteger dLo = planeNum * pLo.W - planeDen * pLo[axis];
            BigInteger dHi = planeDen * pHi[axis] - planeNum * pHi.W;

            BigInteger nx = dHi * pLo.X + dLo * pHi.X;
            BigInteger ny = dHi * pLo.Y + dLo * pHi.Y;
            BigInteger nz = dHi * pLo.Z + dLo * pHi.Z;
            BigInteger nw = dLo * pHi.W + dHi * pLo.W;

            ExactPoint3 cutPt = ExactPoint3.Create(nx, ny, nz, nw);
            mid = st.GetOrAddVertex(cutPt);
            edgeCut[ek] = mid;
            edgeCutKeys.Add(ek);
            return mid;
        }

        static Dictionary<int, CellSplit> SliceCellsExact(
            SliceState st,
            HashSet<int> targetCells,
            List<int> targetCellList,
            int axis,
            BigInteger planeNum,
            BigInteger planeDen,
            int maxCells,
            out HashSet<int> hasNeg,
            out HashSet<int> hasPos,
            out bool budgetExceeded)
        {
            budgetExceeded = false;
            hasNeg = null;
            hasPos = null;
            bool globalSlice = targetCells == null;
            var splits = new Dictionary<int, CellSplit>();
            var edgeCut = new Dictionary<EdgeKey, int>();
            var edgeCutKeys = new List<EdgeKey>();
            var multiEdgeCuts = new Dictionary<EdgeKey, int[]>();
            var multiEdgeCutKeys = new List<EdgeKey>();

            // Step 0: Collect only candidate face indices incident to targetCells (or all live faces on globalSlice).
            var candidateFaces = new List<int>();
            if (globalSlice) {
                for (int fi = 0; fi < st.Faces.Count; ++fi) {
                    if (st.Faces[fi] != null)
                        candidateFaces.Add(fi);
                }
            } else {
                var seen = new HashSet<int>();
                for (int ti = 0; ti < targetCellList.Count; ++ti) {
                    int cid = targetCellList[ti];
                    if (!st.CellToFaces.TryGetValue(cid, out List<int> cfaces))
                        continue;
                    for (int k = 0; k < cfaces.Count; ++k) {
                        int fi = cfaces[k];
                        if (seen.Add(fi))
                            candidateFaces.Add(fi);
                    }
                }
                candidateFaces.Sort();
            }
            long visitWeight = ComputePlaneVisitWeight(planeNum, planeDen);
            long weightedVisits = (long)candidateFaces.Count * visitWeight;
            if (st.MaxSliceFaceVisits > 0 && st.SliceFaceVisitCount + weightedVisits > st.MaxSliceFaceVisits) {
                st.ExceededMaxSliceFaceVisits = true;
                budgetExceeded = true;
                return splits;
            }
            st.SliceFaceVisitCount += weightedVisits;

            // Step 1: Classify and split straddling polygonal faces locally.
            var touchedFaces = new List<int>(candidateFaces.Count + 16);
            var touchedSides = new List<sbyte>(candidateFaces.Count + 16); // -1 = Neg, +1 = Pos, 0 = Coplanar
            var touchedSet = new HashSet<int>();
            var splitChildren = new List<WorkFace>();
            var splitChildSides = new List<sbyte>();

            for (int ci = 0; ci < candidateFaces.Count; ++ci) {
                int fi = candidateFaces[ci];
                WorkFace f = st.Faces[fi];
                if (f == null) continue;

                bool anyNeg = false, anyPos = false;
                int loopCount = 1 + f.HoleLoops.Length;
                for (int li = 0; li < loopCount; ++li) {
                    int[] loop = li == 0 ? f.OuterLoop : f.HoleLoops[li - 1];
                    for (int k = 0; k < loop.Length; ++k) {
                        int s = CompareCoordToPlane(st.ExactVertices[loop[k]], axis, planeNum, planeDen);
                        if (s < 0) anyNeg = true;
                        else if (s > 0) anyPos = true;
                    }
                }

                if (!anyNeg && !anyPos) {
                    touchedFaces.Add(fi);
                    touchedSides.Add(0);
                    touchedSet.Add(fi);
                } else if (!anyPos) {
                    touchedFaces.Add(fi);
                    touchedSides.Add(-1);
                    touchedSet.Add(fi);
                } else if (!anyNeg) {
                    touchedFaces.Add(fi);
                    touchedSides.Add(+1);
                    touchedSet.Add(fi);
                } else {
                    splitChildren.Clear();
                    splitChildSides.Clear();
                    SplitStraddlingFaceExact(st, f, axis, planeNum, planeDen, edgeCut, edgeCutKeys, multiEdgeCuts, multiEdgeCutKeys, splitChildren, splitChildSides);
                    st.RemoveFace(fi);
                    for (int si = 0; si < splitChildren.Count; ++si) {
                        int newFi = st.AddFace(splitChildren[si]);
                        touchedFaces.Add(newFi);
                        touchedSides.Add(splitChildSides[si]);
                        touchedSet.Add(newFi);
                    }
                    if (st.MaxFaces > 0 && st.LiveFaceCount > st.MaxFaces) {
                        st.ExceededMaxFaces = true;
                        budgetExceeded = true;
                        return splits;
                    }
                }
            }

            // Step 1b: Insert single-edge cut vertices into untouched neighbor faces (via EdgeToFaces in O(deg))
            // and subdivided spanning on-plane edges into any non-split neighbor faces so ZERO T-junctions exist.
            if (!globalSlice && edgeCutKeys.Count > 0) {
                var neighborSet = new HashSet<int>();
                var neighborList = new List<int>();
                for (int ki = 0; ki < edgeCutKeys.Count; ++ki) {
                    EdgeKey ek = edgeCutKeys[ki];
                    if (!st.EdgeToFaces.TryGetValue(ek, out List<int> efaces))
                        continue;
                    for (int k = 0; k < efaces.Count; ++k) {
                        int fi = efaces[k];
                        if (!touchedSet.Contains(fi) && neighborSet.Add(fi))
                            neighborList.Add(fi);
                    }
                }
                if (neighborList.Count > 0) {
                    neighborList.Sort();
                    for (int ni = 0; ni < neighborList.Count; ++ni) {
                        int fi = neighborList[ni];
                        st.UnregisterFaceEdges(fi);
                        InsertCutVerticesIntoFace(st.Faces[fi], edgeCut);
                        st.RegisterFaceEdges(fi);
                    }
                }
            }
            if (multiEdgeCutKeys.Count > 0) {
                var multiSet = new HashSet<int>();
                var multiList = new List<int>();
                for (int ki = 0; ki < multiEdgeCutKeys.Count; ++ki) {
                    EdgeKey ek = multiEdgeCutKeys[ki];
                    if (!st.EdgeToFaces.TryGetValue(ek, out List<int> efaces))
                        continue;
                    for (int k = 0; k < efaces.Count; ++k) {
                        int fi = efaces[k];
                        if (multiSet.Add(fi))
                            multiList.Add(fi);
                    }
                }
                if (multiList.Count > 0) {
                    multiList.Sort();
                    for (int mi = 0; mi < multiList.Count; ++mi) {
                        int fi = multiList[mi];
                        st.UnregisterFaceEdges(fi);
                        InsertMultiCutVerticesIntoFace(st.Faces[fi], multiEdgeCuts);
                        st.RegisterFaceEdges(fi);
                    }
                }
            }

            // Step 2: Determine which target cells strictly straddle the plane (have faces on BOTH Neg and Pos).
            hasNeg = new HashSet<int>();
            hasPos = new HashSet<int>();
            var hasNegList = new List<int>();

            for (int ti = 0; ti < touchedFaces.Count; ++ti) {
                int fi = touchedFaces[ti];
                sbyte s = touchedSides[ti];
                WorkFace f = st.Faces[fi];
                MarkCellSide(f.BackCell, s, f.Plane, true, globalSlice, targetCells, axis, hasNeg, hasNegList, hasPos);
                MarkCellSide(f.FrontCell, s, f.Plane, false, globalSlice, targetCells, axis, hasNeg, hasNegList, hasPos);
            }

            var splitCellIds = new List<int>();
            for (int i = 0; i < hasNegList.Count; ++i) {
                int cid = hasNegList[i];
                if (hasPos.Contains(cid))
                    splitCellIds.Add(cid);
            }
            splitCellIds.Sort();

            if (splitCellIds.Count == 0)
                return splits;

            if (maxCells > 0 && st.CellMaterials.Count + splitCellIds.Count > maxCells) {
                budgetExceeded = true;
                return splits;
            }

            var cellToNeg = new Dictionary<int, int>(splitCellIds.Count);
            var cellToPos = new Dictionary<int, int>(splitCellIds.Count);
            for (int i = 0; i < splitCellIds.Count; ++i) {
                int cid = splitCellIds[i];
                int mat = st.CellMaterials[cid];
                int negId = st.NextCellId++;
                int posId = st.NextCellId++;
                st.CellMaterials.Remove(cid);
                st.CellMaterials[negId] = mat;
                st.CellMaterials[posId] = mat;
                cellToNeg[cid] = negId;
                cellToPos[cid] = posId;
                splits[cid] = new CellSplit(negId, posId);
            }

            // Step 3: Collect exact 2D cap boundary edges on coord[axis] = planeNum/planeDen via exact algebraic cap identity.
            var capEdgesByCell = new Dictionary<int, DirectedEdgeBag>(splitCellIds.Count);
            for (int i = 0; i < splitCellIds.Count; ++i)
                capEdgesByCell[splitCellIds[i]] = new DirectedEdgeBag();

            // Step 4: Remap BackCell and FrontCell on touched faces while collecting cap edges.
            for (int ti = 0; ti < touchedFaces.Count; ++ti) {
                int fi = touchedFaces[ti];
                sbyte s = touchedSides[ti];
                WorkFace f = st.Faces[fi];
                int origBack = f.BackCell;
                int origFront = f.FrontCell;

                if (origBack > 0 && capEdgesByCell.TryGetValue(origBack, out DirectedEdgeBag backCap))
                    ContributeCapEdges(st.ExactVertices, f, false, s, axis, planeNum, planeDen, backCap);
                if (origFront > 0 && capEdgesByCell.TryGetValue(origFront, out DirectedEdgeBag frontCap))
                    ContributeCapEdges(st.ExactVertices, f, true, s, axis, planeNum, planeDen, frontCap);

                int newBack = origBack;
                int newFront = origFront;
                if (s == -1) {
                    if (cellToNeg.TryGetValue(origBack, out int bn)) newBack = bn;
                    if (cellToNeg.TryGetValue(origFront, out int fn)) newFront = fn;
                } else if (s == +1) {
                    if (cellToPos.TryGetValue(origBack, out int bp)) newBack = bp;
                    if (cellToPos.TryGetValue(origFront, out int fp)) newFront = fp;
                } else if (s == 0) {
                    int nSign = f.Plane.NormalComponent(axis).Sign;
                    if (nSign > 0) {
                        // Back is on Neg side, Front is on Pos side.
                        if (cellToNeg.TryGetValue(origBack, out int bn)) newBack = bn;
                        if (cellToPos.TryGetValue(origFront, out int fp)) newFront = fp;
                    } else if (nSign < 0) {
                        // Back is on Pos side, Front is on Neg side.
                        if (cellToPos.TryGetValue(origBack, out int bp)) newBack = bp;
                        if (cellToNeg.TryGetValue(origFront, out int fn)) newFront = fn;
                    }
                }

                st.RemapFaceCells(fi, newBack, newFront);
            }

            // Step 5: Emit exact shared polygonal cap faces (directly as polygons with optional holes, ZERO cap triangulation!).
            ExactPlaneKey posAxisPlane = CreateAxisPlane(axis, planeNum, planeDen);
            for (int i = 0; i < splitCellIds.Count; ++i) {
                int oldId = splitCellIds[i];
                CellSplit sp = splits[oldId];
                DirectedEdgeBag edgeBag = capEdgesByCell[oldId];
                if (edgeBag.Count == 0) continue;

                List<Polygon2D> capPolys = ExtractExact2DPolygons(st, edgeBag, posAxisPlane);
                for (int pi = 0; pi < capPolys.Count; ++pi) {
                    Polygon2D poly = capPolys[pi];
                    st.AddFace(new WorkFace {
                        BackCell = sp.NegId,
                        FrontCell = sp.PosId,
                        OuterLoop = poly.OuterLoop,
                        HoleLoops = poly.HoleLoops,
                        Plane = posAxisPlane
                    });
                }
                if (st.MaxFaces > 0 && st.LiveFaceCount > st.MaxFaces) {
                    st.ExceededMaxFaces = true;
                    budgetExceeded = true;
                    return splits;
                }
            }

            return splits;
        }

        sealed class DirectedEdgeBag
        {
            public readonly Dictionary<long, int> Counts = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            public readonly List<long> Keys = new List<long>();
            public int Count => Counts.Count;

            public void Toggle(int u, int v)
            {
                if (u == v) return;
                long rev = DirectedEdgeKey(v, u);
                if (Counts.TryGetValue(rev, out int rc) && rc > 0) {
                    if (rc == 1) Counts.Remove(rev);
                    else Counts[rev] = rc - 1;
                } else {
                    long fwd = DirectedEdgeKey(u, v);
                    if (!Counts.TryGetValue(fwd, out int fc))
                        Keys.Add(fwd);
                    Counts[fwd] = fc + 1;
                }
            }

            public List<long> ExtractSortedActiveEdges(out Dictionary<long, int> rem)
            {
                var sorted = new List<long>(Counts.Count);
                rem = new Dictionary<long, int>(Counts.Count, EdgeKeyComparer.Instance);
                for (int i = 0; i < Keys.Count; ++i) {
                    long k = Keys[i];
                    if (Counts.TryGetValue(k, out int c) && c > 0 && !rem.ContainsKey(k)) {
                        rem[k] = c;
                        for (int t = 0; t < c; ++t)
                            sorted.Add(k);
                    }
                }
                sorted.Sort();
                return sorted;
            }
        }

        static ExactPlaneKey CreateAxisPlane(int axis, BigInteger planeNum, BigInteger planeDen)
        {
            // planeDen * x[axis] = planeNum, normal = +e_axis * planeDen (reduced by gcd).
            if (axis == 0) return ExactPlaneKey.Create(planeDen, BigInteger.Zero, BigInteger.Zero, planeNum);
            if (axis == 1) return ExactPlaneKey.Create(BigInteger.Zero, planeDen, BigInteger.Zero, planeNum);
            return ExactPlaneKey.Create(BigInteger.Zero, BigInteger.Zero, planeDen, planeNum);
        }

        static void MarkCellSide(
            int cellId, sbyte side, ExactPlaneKey plane, bool isBack,
            bool globalSlice, HashSet<int> targetCells, int axis,
            HashSet<int> hasNeg, List<int> hasNegList, HashSet<int> hasPos)
        {
            if (cellId <= 0) return;
            if (!globalSlice && !targetCells.Contains(cellId)) return;
            if (side == -1) {
                if (hasNeg.Add(cellId)) hasNegList.Add(cellId);
            } else if (side == +1) {
                hasPos.Add(cellId);
            } else if (side == 0) {
                int nSign = plane.NormalComponent(axis).Sign;
                if (!isBack) nSign = -nSign;
                if (nSign > 0) {
                    if (hasNeg.Add(cellId)) hasNegList.Add(cellId);
                } else if (nSign < 0) {
                    hasPos.Add(cellId);
                }
            }
        }

        static void ContributeCapEdges(
            List<ExactPoint3> verts,
            WorkFace f, bool reversed, sbyte side,
            int axis, BigInteger planeNum, BigInteger planeDen,
            DirectedEdgeBag capEdges)
        {
            if (side == +1) {
                int loopCount = 1 + f.HoleLoops.Length;
                for (int li = 0; li < loopCount; ++li) {
                    int[] loop = li == 0 ? f.OuterLoop : f.HoleLoops[li - 1];
                    int n = loop.Length;
                    for (int k = 0; k < n; ++k) {
                        int u = reversed ? loop[(k + 1) % n] : loop[k];
                        int v = reversed ? loop[k] : loop[(k + 1) % n];
                        if (CompareCoordToPlane(verts[u], axis, planeNum, planeDen) == 0 &&
                            CompareCoordToPlane(verts[v], axis, planeNum, planeDen) == 0) {
                            capEdges.Toggle(u, v);
                        }
                    }
                }
            } else if (side == 0) {
                int nSign = f.Plane.NormalComponent(axis).Sign;
                if (reversed) nSign = -nSign;
                if (nSign < 0) {
                    int loopCount = 1 + f.HoleLoops.Length;
                    for (int li = 0; li < loopCount; ++li) {
                        int[] loop = li == 0 ? f.OuterLoop : f.HoleLoops[li - 1];
                        int n = loop.Length;
                        for (int k = 0; k < n; ++k) {
                            int u = reversed ? loop[(k + 1) % n] : loop[k];
                            int v = reversed ? loop[k] : loop[(k + 1) % n];
                            capEdges.Toggle(u, v);
                        }
                    }
                }
            }
        }

        static void SplitStraddlingFaceExact(
            SliceState st,
            WorkFace f,
            int axis, BigInteger planeNum, BigInteger planeDen,
            Dictionary<EdgeKey, int> edgeCut,
            List<EdgeKey> edgeCutKeys,
            Dictionary<EdgeKey, int[]> multiEdgeCuts,
            List<EdgeKey> multiEdgeCutKeys,
            List<WorkFace> outFaces, List<sbyte> outSides)
        {
            // Cut line tangent d = N x e_axis points with Neg (x_a < P/Q) to its LEFT on face plane.
            BigInteger dx, dy, dz;
            if (axis == 0) {
                dx = BigInteger.Zero; dy = f.Plane.NZ; dz = -f.Plane.NY;
            } else if (axis == 1) {
                dx = -f.Plane.NZ; dy = BigInteger.Zero; dz = f.Plane.NX;
            } else {
                dx = f.Plane.NY; dy = -f.Plane.NX; dz = BigInteger.Zero;
            }
            BigInteger adx = BigInteger.Abs(dx), ady = BigInteger.Abs(dy), adz = BigInteger.Abs(dz);
            int lineAxis = (adx >= ady && adx >= adz) ? 0 : (ady >= adz ? 1 : 2);
            int lineSign = (lineAxis == 0 ? dx : (lineAxis == 1 ? dy : dz)).Sign;

            var negEdges = new DirectedEdgeBag();
            var posEdges = new DirectedEdgeBag();
            var onPlaneSet = new HashSet<int>();
            var onPlane = new List<int>();

            int loopCount = 1 + f.HoleLoops.Length;
            for (int li = 0; li < loopCount; ++li) {
                int[] loop = li == 0 ? f.OuterLoop : f.HoleLoops[li - 1];
                int n = loop.Length;
                for (int k = 0; k < n; ++k) {
                    int u = loop[k];
                    int v = loop[(k + 1) % n];
                    int su = CompareCoordToPlane(st.ExactVertices[u], axis, planeNum, planeDen);
                    int sv = CompareCoordToPlane(st.ExactVertices[v], axis, planeNum, planeDen);

                    if (su == 0 && onPlaneSet.Add(u)) onPlane.Add(u);
                    if (sv == 0 && onPlaneSet.Add(v)) onPlane.Add(v);

                    if (su == 0 && sv == 0) {
                        int cmp = CompareCoordsExact(st.ExactVertices[u], st.ExactVertices[v], lineAxis) * lineSign;
                        if (cmp < 0)
                            negEdges.Toggle(u, v);
                        else if (cmp > 0)
                            posEdges.Toggle(u, v);
                    } else if (su <= 0 && sv <= 0) {
                        negEdges.Toggle(u, v);
                    } else if (su >= 0 && sv >= 0) {
                        posEdges.Toggle(u, v);
                    } else {
                        int m = GetOrCreateEdgeCut(st, edgeCut, edgeCutKeys, u, v, axis, planeNum, planeDen);
                        if (onPlaneSet.Add(m)) onPlane.Add(m);
                        if (su < 0) {
                            negEdges.Toggle(u, m);
                            posEdges.Toggle(m, v);
                        } else {
                            posEdges.Toggle(u, m);
                            negEdges.Toggle(m, v);
                        }
                    }
                }
            }

            // Sort all on-plane vertices along +d and close negEdges / posEdges with exact opposite cut segments.
            onPlane.Sort((a, b) => {
                int c = CompareCoordsExact(st.ExactVertices[a], st.ExactVertices[b], lineAxis) * lineSign;
                return c != 0 ? c : a.CompareTo(b);
            });

            // Belt-and-suspenders: if any existing on-plane boundary edge spans intermediate on-plane vertices, subdivide it
            // and record the ordered subdivision so neighbor faces receive the same vertices (zero T-junctions).
            var onPlaneRank = new Dictionary<int, int>(onPlane.Count);
            for (int i = 0; i < onPlane.Count; ++i) onPlaneRank[onPlane[i]] = i;
            SubdivideSpanningOnPlaneEdges(negEdges, onPlane, onPlaneRank, multiEdgeCuts, multiEdgeCutKeys);
            SubdivideSpanningOnPlaneEdges(posEdges, onPlane, onPlaneRank, multiEdgeCuts, multiEdgeCutKeys);

            // Compute net in-degree minus out-degree at each on-plane vertex in negEdges.
            var deltaNeg = new Dictionary<int, int>(onPlane.Count);
            var visitedNegKeys = new HashSet<long>(EdgeKeyComparer.Instance);
            for (int ki = 0; ki < negEdges.Keys.Count; ++ki) {
                long ek = negEdges.Keys[ki];
                if (!visitedNegKeys.Add(ek)) continue;
                if (!negEdges.Counts.TryGetValue(ek, out int cnt) || cnt <= 0) continue;
                int u = (int)(ek >> 32);
                int v = (int)(ek & 0xFFFFFFFFL);
                if (onPlaneSet.Contains(u)) {
                    deltaNeg.TryGetValue(u, out int cur);
                    deltaNeg[u] = cur - cnt;
                }
                if (onPlaneSet.Contains(v)) {
                    deltaNeg.TryGetValue(v, out int cur);
                    deltaNeg[v] = cur + cnt;
                }
            }

            int balance = 0;
            for (int i = 0; i + 1 < onPlane.Count; ++i) {
                int w0 = onPlane[i];
                int w1 = onPlane[i + 1];
                if (deltaNeg.TryGetValue(w0, out int d0))
                    balance += d0;
                for (int b = 0; b < balance; ++b) {
                    negEdges.Toggle(w0, w1);
                    posEdges.Toggle(w1, w0);
                }
            }

            List<Polygon2D> negPolys = ExtractExact2DPolygons(st, negEdges, f.Plane);
            for (int i = 0; i < negPolys.Count; ++i) {
                outFaces.Add(new WorkFace {
                    BackCell = f.BackCell,
                    FrontCell = f.FrontCell,
                    OuterLoop = negPolys[i].OuterLoop,
                    HoleLoops = negPolys[i].HoleLoops,
                    Plane = f.Plane
                });
                outSides.Add(-1);
            }

            List<Polygon2D> posPolys = ExtractExact2DPolygons(st, posEdges, f.Plane);
            for (int i = 0; i < posPolys.Count; ++i) {
                outFaces.Add(new WorkFace {
                    BackCell = f.BackCell,
                    FrontCell = f.FrontCell,
                    OuterLoop = posPolys[i].OuterLoop,
                    HoleLoops = posPolys[i].HoleLoops,
                    Plane = f.Plane
                });
                outSides.Add(+1);
            }
        }

        static void SubdivideSpanningOnPlaneEdges(
            DirectedEdgeBag edges,
            List<int> onPlane,
            Dictionary<int, int> onPlaneRank,
            Dictionary<EdgeKey, int[]> multiEdgeCuts,
            List<EdgeKey> multiEdgeCutKeys)
        {
            if (onPlane.Count <= 2) return;
            List<long> splitKeys = null;
            List<int> splitCounts = null;
            var seen = new HashSet<long>(EdgeKeyComparer.Instance);
            for (int ki = 0; ki < edges.Keys.Count; ++ki) {
                long key = edges.Keys[ki];
                if (!seen.Add(key)) continue;
                if (!edges.Counts.TryGetValue(key, out int cnt) || cnt <= 0) continue;
                int u = (int)(key >> 32);
                int v = (int)(key & 0xFFFFFFFFL);
                if (onPlaneRank.TryGetValue(u, out int ru) && onPlaneRank.TryGetValue(v, out int rv)) {
                    if (Math.Abs(rv - ru) > 1) {
                        if (splitKeys == null) {
                            splitKeys = new List<long>();
                            splitCounts = new List<int>();
                        }
                        splitKeys.Add(key);
                        splitCounts.Add(cnt);
                    }
                }
            }
            if (splitKeys == null) return;
            for (int i = 0; i < splitKeys.Count; ++i) {
                long key = splitKeys[i];
                int cnt = splitCounts[i];
                edges.Counts.Remove(key);
                int u = (int)(key >> 32);
                int v = (int)(key & 0xFFFFFFFFL);
                int ru = onPlaneRank[u];
                int rv = onPlaneRank[v];
                int step = rv > ru ? 1 : -1;
                for (int r = ru; r != rv; r += step) {
                    int a = onPlane[r], b = onPlane[r + step];
                    for (int c = 0; c < cnt; ++c)
                        edges.Toggle(a, b);
                }

                // Store intermediate vertices ordered from min(u, v) -> max(u, v) so any neighbor face can expand cleanly.
                EdgeKey ek = EdgeKey.Undirected(u, v);
                if (!multiEdgeCuts.ContainsKey(ek)) {
                    int rStart = u < v ? ru : rv;
                    int rEnd = u < v ? rv : ru;
                    int dir = rEnd > rStart ? 1 : -1;
                    int midCount = Math.Abs(rEnd - rStart) - 1;
                    var mids = new int[midCount];
                    int idx = 0;
                    for (int r = rStart + dir; r != rEnd; r += dir)
                        mids[idx++] = onPlane[r];
                    multiEdgeCuts[ek] = mids;
                    multiEdgeCutKeys.Add(ek);
                }
            }
        }

        static void InsertMultiCutVerticesIntoFace(WorkFace f, Dictionary<EdgeKey, int[]> multiEdgeCuts)
        {
            f.OuterLoop = InsertMultiCutVerticesIntoLoop(f.OuterLoop, multiEdgeCuts);
            for (int h = 0; h < f.HoleLoops.Length; ++h)
                f.HoleLoops[h] = InsertMultiCutVerticesIntoLoop(f.HoleLoops[h], multiEdgeCuts);
        }

        static int[] InsertMultiCutVerticesIntoLoop(int[] loop, Dictionary<EdgeKey, int[]> multiEdgeCuts)
        {
            int n = loop.Length;
            bool any = false;
            for (int k = 0; k < n; ++k) {
                int u = loop[k], v = loop[(k + 1) % n];
                if (multiEdgeCuts.ContainsKey(EdgeKey.Undirected(u, v))) {
                    any = true;
                    break;
                }
            }
            if (!any) return loop;

            var expanded = new List<int>(n + 4);
            for (int k = 0; k < n; ++k) {
                int u = loop[k], v = loop[(k + 1) % n];
                expanded.Add(u);
                if (multiEdgeCuts.TryGetValue(EdgeKey.Undirected(u, v), out int[] mids)) {
                    if (u < v) {
                        for (int i = 0; i < mids.Length; ++i) expanded.Add(mids[i]);
                    } else {
                        for (int i = mids.Length - 1; i >= 0; --i) expanded.Add(mids[i]);
                    }
                }
            }
            return expanded.ToArray();
        }

        static void InsertCutVerticesIntoFace(WorkFace f, Dictionary<EdgeKey, int> edgeCut)
        {
            f.OuterLoop = InsertCutVerticesIntoLoop(f.OuterLoop, edgeCut);
            for (int h = 0; h < f.HoleLoops.Length; ++h)
                f.HoleLoops[h] = InsertCutVerticesIntoLoop(f.HoleLoops[h], edgeCut);
        }

        static int[] InsertCutVerticesIntoLoop(int[] loop, Dictionary<EdgeKey, int> edgeCut)
        {
            int n = loop.Length;
            bool any = false;
            for (int k = 0; k < n; ++k) {
                int u = loop[k], v = loop[(k + 1) % n];
                if (edgeCut.TryGetValue(EdgeKey.Undirected(u, v), out int m) && m != u && m != v) {
                    any = true;
                    break;
                }
            }
            if (!any) return loop;

            var expanded = new List<int>(n + 2);
            for (int k = 0; k < n; ++k) {
                int u = loop[k], v = loop[(k + 1) % n];
                expanded.Add(u);
                if (edgeCut.TryGetValue(EdgeKey.Undirected(u, v), out int m) && m != u && m != v)
                    expanded.Add(m);
            }
            return expanded.ToArray();
        }

        static HashSet<int> FindBoundaryOrInterfaceCells(SliceState st)
        {
            var set = new HashSet<int>();
            for (int fi = 0; fi < st.Faces.Count; ++fi) {
                WorkFace f = st.Faces[fi];
                if (f == null) continue;
                if (f.FrontCell <= 0) {
                    if (f.BackCell > 0) set.Add(f.BackCell);
                } else {
                    if (st.CellMaterials[f.BackCell] != st.CellMaterials[f.FrontCell]) {
                        set.Add(f.BackCell);
                        set.Add(f.FrontCell);
                    }
                }
            }
            return set;
        }

        static void UpdateChildBoxes(
            Dictionary<int, ExactBox3> cellBoxes,
            List<int> active,
            Dictionary<int, CellSplit> splits,
            HashSet<int> hasNeg,
            HashSet<int> hasPos,
            int axis,
            ExactRational c)
        {
            for (int i = 0; i < active.Count; ++i) {
                int oldId = active[i];
                if (!cellBoxes.TryGetValue(oldId, out ExactBox3 b))
                    continue;
                if (splits.TryGetValue(oldId, out CellSplit sp)) {
                    cellBoxes.Remove(oldId);
                    cellBoxes[sp.NegId] = b.WithMax(axis, c);
                    cellBoxes[sp.PosId] = b.WithMin(axis, c);
                } else if (hasNeg.Contains(oldId)) {
                    cellBoxes[oldId] = b.WithMax(axis, c);
                } else if (hasPos.Contains(oldId)) {
                    cellBoxes[oldId] = b.WithMin(axis, c);
                }
            }
        }

        // ---------------------------------------------------------------------------
        // Step 3: Exact 2D loop extraction, pinch-vertex resolution, and hole assignment
        // ---------------------------------------------------------------------------

        readonly struct Polygon2D
        {
            public readonly int[] OuterLoop;
            public readonly int[][] HoleLoops;
            public Polygon2D(int[] outer, int[][] holes) { OuterLoop = outer; HoleLoops = holes; }
        }

        static void GetProjectionAxes(ExactPlaneKey plane, out int uAxis, out int vAxis, out int sign)
        {
            // Cyclic axes: (1, 2) for X, (2, 0) for Y, (0, 1) for Z so e_u x e_v = +e_domAxis.
            if (plane.DomAxis == 0) { uAxis = 1; vAxis = 2; }
            else if (plane.DomAxis == 1) { uAxis = 2; vAxis = 0; }
            else { uAxis = 0; vAxis = 1; }
            sign = plane.DomSign;
        }

        /// <summary>Exact sign of 2D orientation (b - a) x (c - a) in (uAxis, vAxis), before plane.DomSign.</summary>
        static int Orient2dRawExact(ExactPoint3 a, ExactPoint3 b, ExactPoint3 c, int uAxis, int vAxis)
        {
            BigInteger au = a[uAxis], av = a[vAxis], aw = a.W;
            BigInteger bu = b[uAxis], bv = b[vAxis], bw = b.W;
            BigInteger cu = c[uAxis], cv = c[vAxis], cw = c.W;
            BigInteger det = aw * (bu * cv - bv * cu) - bw * (au * cv - av * cu) + cw * (au * bv - av * bu);
            return det.Sign;
        }

        static List<Polygon2D> ExtractExact2DPolygons(
            SliceState st,
            DirectedEdgeBag edgeBag,
            ExactPlaneKey plane)
        {
            var result = new List<Polygon2D>();
            if (edgeBag.Count == 0) return result;
            if (edgeBag.Count < 3) {
                st.DroppedUnclosedLoopCount++;
                return result;
            }
            List<ExactPoint3> verts = st.ExactVertices;

            GetProjectionAxes(plane, out int uAxis, out int vAxis, out int domSign);

            // Build deterministic sorted adjacency list of directed edges.
            List<long> sortedEdges = edgeBag.ExtractSortedActiveEdges(out Dictionary<long, int> rem);
            if (sortedEdges.Count < 3) {
                if (sortedEdges.Count > 0) st.DroppedUnclosedLoopCount++;
                return result;
            }

            var adj = new Dictionary<int, List<int>>();
            for (int i = 0; i < sortedEdges.Count; ++i) {
                long ek = sortedEdges[i];
                int u = (int)(ek >> 32);
                int v = (int)(ek & 0xFFFFFFFFL);
                if (!adj.TryGetValue(u, out List<int> outs)) {
                    outs = new List<int>();
                    adj[u] = outs;
                }
                outs.Add(v);
            }

            var rawLoops = new List<int[]>();

            for (int ei = 0; ei < sortedEdges.Count; ++ei) {
                long startKey = sortedEdges[ei];
                if (!rem.TryGetValue(startKey, out int sc) || sc <= 0)
                    continue;

                int startU = (int)(startKey >> 32);
                int curV = (int)(startKey & 0xFFFFFFFFL);
                ConsumeEdge(rem, startKey);

                var loop = new List<int> { startU };
                int prevU = startU;
                int guard = 0;
                int maxSteps = sortedEdges.Count + 4;

                while (curV != startU && guard++ < maxSteps) {
                    loop.Add(curV);
                    if (!adj.TryGetValue(curV, out List<int> outs))
                        break;

                    int nextV = -1;
                    // Count available outgoing edges at curV.
                    int availCount = 0;
                    int singleCand = -1;
                    for (int k = 0; k < outs.Count; ++k) {
                        int cand = outs[k];
                        long ck = DirectedEdgeKey(curV, cand);
                        if (rem.TryGetValue(ck, out int cc) && cc > 0) {
                            availCount++;
                            singleCand = cand;
                        }
                    }

                    if (availCount == 0) {
                        break;
                    } else if (availCount == 1) {
                        nextV = singleCand;
                    } else {
                        // Pinch vertex: pick outgoing edge with smallest positive CLOCKWISE angle from (prevU - curV)
                        // in oriented 2D plane (so the interior on the LEFT is hugged strictly without crossing).
                        nextV = PickSmallestClockwiseTurnExact(verts, prevU, curV, outs, rem, uAxis, vAxis, domSign);
                    }

                    if (nextV < 0) break;
                    ConsumeEdge(rem, DirectedEdgeKey(curV, nextV));
                    prevU = curV;
                    curV = nextV;
                }

                if (curV == startU && loop.Count >= 3)
                    rawLoops.Add(CanonicalizeLoopStart(loop));
                else
                    st.DroppedUnclosedLoopCount++;
            }

            if (rawLoops.Count == 0)
                return result;

            // Classify loops by exact 2D signed area: positive = outer CCW, negative = CW hole.
            var outers = new List<OuterLoopInfo>();
            var holes = new List<int[]>();

            for (int i = 0; i < rawLoops.Count; ++i) {
                ExactRational area2 = SignedArea2DExact(verts, rawLoops[i], uAxis, vAxis, domSign);
                if (area2.Sign > 0)
                    outers.Add(new OuterLoopInfo(rawLoops[i], area2));
                else if (area2.Sign < 0)
                    holes.Add(rawLoops[i]);
                else
                    st.DroppedZeroAreaLoopCount++;
            }

            if (outers.Count == 0) {
                st.DroppedUnassignedHoleCount += holes.Count;
                return result;
            }

            if (outers.Count == 1) {
                result.Add(new Polygon2D(outers[0].Loop, holes.ToArray()));
                return result;
            }

            // Assign each hole to its smallest enclosing outer loop using exact 2D ray casting.
            // Pick a test point on each hole that does not lie on the candidate outer loop's boundary (avoiding pinch vertices).
            for (int hi = 0; hi < holes.Count; ++hi) {
                int[] hole = holes[hi];
                int bestOuter = -1;
                for (int oi = 0; oi < outers.Count; ++oi) {
                    int[] outerLoop = outers[oi].Loop;
                    ExactPoint3 testPt = PickHoleTestPointOffLoop(hole, outerLoop, verts, uAxis, vAxis);
                    if (!PointInLoop2DExact(testPt, verts, outerLoop, uAxis, vAxis))
                        continue;
                    if (bestOuter < 0 || outers[oi].Area2.CompareTo(outers[bestOuter].Area2) < 0)
                        bestOuter = oi;
                }
                if (bestOuter >= 0)
                    outers[bestOuter].Holes.Add(hole);
                else
                    st.DroppedUnassignedHoleCount++;
            }

            for (int oi = 0; oi < outers.Count; ++oi)
                result.Add(new Polygon2D(outers[oi].Loop, outers[oi].Holes.ToArray()));

            return result;
        }

        static ExactPoint3 PickHoleTestPointOffLoop(
            int[] hole, int[] outerLoop, List<ExactPoint3> verts, int uAxis, int vAxis)
        {
            // First try exact midpoints of hole edges (never a shared pinch vertex unless the whole edge lies on outerLoop).
            int hn = hole.Length;
            for (int k = 0; k < hn; ++k) {
                ExactPoint3 a = verts[hole[k]];
                ExactPoint3 b = verts[hole[(k + 1) % hn]];
                ExactPoint3 mid = ExactPoint3.Create(
                    a.X * b.W + b.X * a.W,
                    a.Y * b.W + b.Y * a.W,
                    a.Z * b.W + b.Z * a.W,
                    a.W * b.W * 2);
                if (!IsPointOnLoop2DExact(mid, verts, outerLoop, uAxis, vAxis))
                    return mid;
            }
            // Fallback: try any hole vertex not on outerLoop.
            for (int k = 0; k < hn; ++k) {
                ExactPoint3 p = verts[hole[k]];
                if (!IsPointOnLoop2DExact(p, verts, outerLoop, uAxis, vAxis))
                    return p;
            }
            return verts[hole[0]];
        }

        static bool IsPointOnLoop2DExact(
            ExactPoint3 pt, List<ExactPoint3> verts, int[] loop, int uAxis, int vAxis)
        {
            int n = loop.Length;
            for (int k = 0; k < n; ++k) {
                ExactPoint3 a = verts[loop[k]];
                ExactPoint3 b = verts[loop[(k + 1) % n]];
                // Check bounding box in (u, v) first.
                int cmpAu = CompareCoordsExact(pt, a, uAxis);
                int cmpBu = CompareCoordsExact(pt, b, uAxis);
                if ((cmpAu < 0 && cmpBu < 0) || (cmpAu > 0 && cmpBu > 0)) continue;
                int cmpAv = CompareCoordsExact(pt, a, vAxis);
                int cmpBv = CompareCoordsExact(pt, b, vAxis);
                if ((cmpAv < 0 && cmpBv < 0) || (cmpAv > 0 && cmpBv > 0)) continue;
                // Exact 2D orientation test: (b - a) x (pt - a) == 0.
                BigInteger au = GetCoord(a, uAxis), av = GetCoord(a, vAxis);
                BigInteger bu = GetCoord(b, uAxis), bv = GetCoord(b, vAxis);
                BigInteger pu = GetCoord(pt, uAxis), pv = GetCoord(pt, vAxis);
                BigInteger du1 = bu * a.W - au * b.W;
                BigInteger dv1 = bv * a.W - av * b.W;
                BigInteger du2 = pu * a.W - au * pt.W;
                BigInteger dv2 = pv * a.W - av * pt.W;
                if ((du1 * dv2 - dv1 * du2).IsZero)
                    return true;
            }
            return false;
        }

        static BigInteger GetCoord(ExactPoint3 p, int axis)
        {
            return axis == 0 ? p.X : (axis == 1 ? p.Y : p.Z);
        }

        sealed class OuterLoopInfo
        {
            public readonly int[] Loop;
            public readonly ExactRational Area2;
            public readonly List<int[]> Holes = new List<int[]>();
            public OuterLoopInfo(int[] loop, ExactRational area2) { Loop = loop; Area2 = area2; }
        }

        static void ConsumeEdge(Dictionary<long, int> rem, long key)
        {
            int c = rem[key];
            if (c <= 1) rem.Remove(key);
            else rem[key] = c - 1;
        }

        static int[] CanonicalizeLoopStart(List<int> loop)
        {
            int n = loop.Count;
            int minIdx = 0;
            for (int i = 1; i < n; ++i)
                if (loop[i] < loop[minIdx]) minIdx = i;
            var arr = new int[n];
            for (int i = 0; i < n; ++i)
                arr[i] = loop[(minIdx + i) % n];
            return arr;
        }

        static int PickSmallestClockwiseTurnExact(
            List<ExactPoint3> verts,
            int prevU, int curV, List<int> outs,
            Dictionary<long, int> rem,
            int uAxis, int vAxis, int domSign)
        {
            ExactPoint3 pPrev = verts[prevU];
            ExactPoint3 pCur = verts[curV];
            // Reference incoming ray r = pPrev - pCur (scaled by positive pPrev.W * pCur.W).
            BigInteger ru = pPrev[uAxis] * pCur.W - pCur[uAxis] * pPrev.W;
            BigInteger rv = pPrev[vAxis] * pCur.W - pCur[vAxis] * pPrev.W;
            if (domSign < 0) rv = -rv;

            int bestCand = -1;
            int bestHalf = 99;
            BigInteger bestU = BigInteger.Zero, bestV = BigInteger.Zero;

            for (int k = 0; k < outs.Count; ++k) {
                int cand = outs[k];
                if (!rem.TryGetValue(DirectedEdgeKey(curV, cand), out int cc) || cc <= 0)
                    continue;

                ExactPoint3 pCand = verts[cand];
                BigInteger vu = pCand[uAxis] * pCur.W - pCur[uAxis] * pCand.W;
                BigInteger vv = pCand[vAxis] * pCur.W - pCur[vAxis] * pCand.W;
                if (domSign < 0) vv = -vv;

                // Orient2d(0, r, v) = ru * vv - rv * vu.
                int side = (ru * vv - rv * vu).Sign;
                int half;
                if (side < 0) half = 0; // strictly CW of r: angle in (0, pi)
                else if (side == 0) {
                    int dot = (ru * vu + rv * vv).Sign;
                    half = dot < 0 ? 1 : 3; // 1 = straight (pi), 3 = U-turn (2*pi)
                } else {
                    half = 2; // strictly CCW of r: angle in (pi, 2*pi)
                }

                bool better;
                if (bestCand < 0 || half < bestHalf) {
                    better = true;
                } else if (half > bestHalf) {
                    better = false;
                } else {
                    // Same half: cand is smaller CW angle than best iff cross(v, best) < 0.
                    int cross = (vu * bestV - vv * bestU).Sign;
                    better = cross < 0 || (cross == 0 && cand < bestCand);
                }

                if (better) {
                    bestCand = cand;
                    bestHalf = half;
                    bestU = vu;
                    bestV = vv;
                }
            }
            return bestCand;
        }

        static ExactRational SignedArea2DExact(
            List<ExactPoint3> verts, int[] loop, int uAxis, int vAxis, int domSign)
        {
            return PolyhedralMesh3.SignedArea2DExact(verts, loop, uAxis, vAxis, domSign);
        }

        /// <summary>
        /// Exact half-open horizontal +u ray casting in (uAxis, vAxis) with infinitesimal shift (+eps, +eps^2).
        /// </summary>
        static bool PointInLoop2DExact(ExactPoint3 pt, List<ExactPoint3> verts, int[] loop, int uAxis, int vAxis)
        {
            bool inside = false;
            int n = loop.Length;
            for (int i = 0; i < n; ++i) {
                ExactPoint3 a = verts[loop[i]];
                ExactPoint3 b = verts[loop[(i + 1) % n]];
                bool aboveA = CompareCoordsExact(a, pt, vAxis) > 0;
                bool aboveB = CompareCoordsExact(b, pt, vAxis) > 0;
                if (aboveA != aboveB) {
                    ExactPoint3 lo = aboveB ? a : b;
                    ExactPoint3 hi = aboveB ? b : a;
                    // Upward edge lo -> hi crosses +u ray to the right of pt iff Orient2d(lo, hi, pt) > 0.
                    if (Orient2dRawExact(lo, hi, pt, uAxis, vAxis) > 0)
                        inside = !inside;
                }
            }
            return inside;
        }

        // ---------------------------------------------------------------------------
        // Step 4: Coplanar face merging per (BackCell, FrontCell, ExactPlane)
        // ---------------------------------------------------------------------------

        readonly struct CoplanarGroupKey : IEquatable<CoplanarGroupKey>
        {
            public readonly int BackCell;
            public readonly int FrontCell;
            public readonly ExactPlaneKey Plane;
            public CoplanarGroupKey(int b, int f, ExactPlaneKey p) { BackCell = b; FrontCell = f; Plane = p; }
            public bool Equals(CoplanarGroupKey o) => BackCell == o.BackCell && FrontCell == o.FrontCell && Plane.Equals(o.Plane);
            public override bool Equals(object obj) => obj is CoplanarGroupKey && Equals((CoplanarGroupKey)obj);
            public override int GetHashCode()
            {
                unchecked { return (BackCell * 397 ^ FrontCell) * 31 + Plane.GetHashCode(); }
            }
        }

        static void MergeCoplanarWorkFaces(SliceState st, bool rebuildIndices = true)
        {
            var groups = new Dictionary<CoplanarGroupKey, List<int>>();
            var orderedKeys = new List<CoplanarGroupKey>();

            for (int fi = 0; fi < st.Faces.Count; ++fi) {
                WorkFace f = st.Faces[fi];
                if (f == null) continue;
                var key = new CoplanarGroupKey(f.BackCell, f.FrontCell, f.Plane);
                if (!groups.TryGetValue(key, out List<int> list)) {
                    list = new List<int>();
                    groups[key] = list;
                    orderedKeys.Add(key);
                }
                list.Add(fi);
            }

            var merged = new List<WorkFace>(orderedKeys.Count);
            for (int ki = 0; ki < orderedKeys.Count; ++ki) {
                CoplanarGroupKey key = orderedKeys[ki];
                List<int> list = groups[key];
                if (list.Count == 1) {
                    merged.Add(st.Faces[list[0]]);
                    continue;
                }

                // Only merge coplanar faces across pure 2-face interior seams (EdgeToFaces[ek].Count == 2, both
                // faces in this coplanar group). Never erase a non-manifold edge shared with a third sheet/wall,
                // otherwise subsequent slicing along that wall creates topological hanging nodes.
                int m = list.Count;
                var faceToLocal = new Dictionary<int, int>(m);
                var parent = new int[m];
                for (int i = 0; i < m; ++i) {
                    faceToLocal[list[i]] = i;
                    parent[i] = i;
                }

                for (int i = 0; i < m; ++i) {
                    WorkFace f = st.Faces[list[i]];
                    int loopCount = 1 + f.HoleLoops.Length;
                    for (int li = 0; li < loopCount; ++li) {
                        int[] loop = li == 0 ? f.OuterLoop : f.HoleLoops[li - 1];
                        int n = loop.Length;
                        for (int k = 0; k < n; ++k) {
                            EdgeKey ek = EdgeKey.Undirected(loop[k], loop[(k + 1) % n]);
                            if (st.EdgeToFaces.TryGetValue(ek, out List<int> inc) && inc.Count == 2) {
                                if (faceToLocal.TryGetValue(inc[0], out int a) &&
                                    faceToLocal.TryGetValue(inc[1], out int b) &&
                                    a != b) {
                                    UfUnion(parent, a, b);
                                }
                            }
                        }
                    }
                }

                var comps = new Dictionary<int, List<int>>();
                var compRoots = new List<int>();
                for (int i = 0; i < m; ++i) {
                    int r = UfFind(parent, i);
                    if (!comps.TryGetValue(r, out List<int> cList)) {
                        cList = new List<int>();
                        comps[r] = cList;
                        compRoots.Add(r);
                    }
                    cList.Add(list[i]);
                }

                for (int ci = 0; ci < compRoots.Count; ++ci) {
                    List<int> comp = comps[compRoots[ci]];
                    if (comp.Count == 1) {
                        merged.Add(st.Faces[comp[0]]);
                        continue;
                    }

                    // Guard against a slit: if two faces connected around an endpoint still share a non-manifold
                    // edge (EdgeToFaces[ek].Count > 2), keep them unmerged so that seam edge is preserved.
                    bool hasInternalNonManifoldSeam = false;
                    var seenNonManifold = new HashSet<EdgeKey>();
                    for (int i = 0; i < comp.Count && !hasInternalNonManifoldSeam; ++i) {
                        WorkFace f = st.Faces[comp[i]];
                        int loopCount = 1 + f.HoleLoops.Length;
                        for (int li = 0; li < loopCount && !hasInternalNonManifoldSeam; ++li) {
                            int[] loop = li == 0 ? f.OuterLoop : f.HoleLoops[li - 1];
                            int n = loop.Length;
                            for (int k = 0; k < n; ++k) {
                                EdgeKey ek = EdgeKey.Undirected(loop[k], loop[(k + 1) % n]);
                                if (st.EdgeToFaces.TryGetValue(ek, out List<int> inc) && inc.Count > 2) {
                                    if (!seenNonManifold.Add(ek)) {
                                        hasInternalNonManifoldSeam = true;
                                        break;
                                    }
                                }
                            }
                        }
                    }

                    if (hasInternalNonManifoldSeam) {
                        for (int i = 0; i < comp.Count; ++i)
                            merged.Add(st.Faces[comp[i]]);
                        continue;
                    }

                    var edgeBag = new DirectedEdgeBag();
                    for (int i = 0; i < comp.Count; ++i) {
                        WorkFace f = st.Faces[comp[i]];
                        int loopCount = 1 + f.HoleLoops.Length;
                        for (int li = 0; li < loopCount; ++li) {
                            int[] loop = li == 0 ? f.OuterLoop : f.HoleLoops[li - 1];
                            int n = loop.Length;
                            for (int k = 0; k < n; ++k)
                                edgeBag.Toggle(loop[k], loop[(k + 1) % n]);
                        }
                    }

                    List<Polygon2D> polys = ExtractExact2DPolygons(st, edgeBag, key.Plane);
                    for (int pi = 0; pi < polys.Count; ++pi) {
                        merged.Add(new WorkFace {
                            BackCell = key.BackCell,
                            FrontCell = key.FrontCell,
                            OuterLoop = polys[pi].OuterLoop,
                            HoleLoops = polys[pi].HoleLoops,
                            Plane = key.Plane
                        });
                    }
                }
            }
            if (rebuildIndices) {
                st.ResetFacesAndRebuildIndices(merged);
            } else {
                st.Faces = merged;
                st.LiveFaceCount = merged.Count;
            }
        }

        // ---------------------------------------------------------------------------
        // Step 5: Exact shell splitting, cavity nesting, compaction, and PolyhedralMesh3 build
        // ---------------------------------------------------------------------------

        readonly struct EdgeIncidentFace
        {
            public readonly int LocalFaceIdx;
            public readonly int Dir;
            public EdgeIncidentFace(int localFaceIdx, int dir) { LocalFaceIdx = localFaceIdx; Dir = dir; }
        }

        static PolyhedralMesh3 FinalizeMesh(
            SliceState st, int maxCells, CancellationToken cancellation, out PolyhedralMesherStatus failStatus, out string error)
        {
            failStatus = PolyhedralMesherStatus.TopologyError;
            error = null;
            if (cancellation.IsCancellationRequested) {
                failStatus = PolyhedralMesherStatus.Cancelled;
                error = "operation was cancelled";
                return null;
            }
            st.CompactFaces(rebuildIndices: false);

            // 1. Compact unused vertices in deterministic order.
            var used = new bool[st.ExactVertices.Count];
            for (int fi = 0; fi < st.Faces.Count; ++fi) {
                WorkFace f = st.Faces[fi];
                MarkLoopUsed(f.OuterLoop, used);
                for (int h = 0; h < f.HoleLoops.Length; ++h)
                    MarkLoopUsed(f.HoleLoops[h], used);
            }

            var vRemap = new int[st.ExactVertices.Count];
            var compactExact = new List<ExactPoint3>();
            for (int i = 0; i < st.ExactVertices.Count; ++i) {
                if (used[i]) {
                    vRemap[i] = compactExact.Count;
                    compactExact.Add(st.ExactVertices[i]);
                } else {
                    vRemap[i] = -1;
                }
            }
            for (int fi = 0; fi < st.Faces.Count; ++fi) {
                WorkFace f = st.Faces[fi];
                RemapLoop(f.OuterLoop, vRemap);
                for (int h = 0; h < f.HoleLoops.Length; ++h)
                    RemapLoop(f.HoleLoops[h], vRemap);
            }

            // 2. Group faces by initial cell ID and split disconnected shells (attaching negative cavities to enclosing outer shells).
            var initialIds = new List<int>(st.CellMaterials.Count);
            for (int cid = 1; cid < st.NextCellId; ++cid) {
                if (st.CellMaterials.ContainsKey(cid))
                    initialIds.Add(cid);
            }

            var cellToFaces = new Dictionary<int, List<int>>(initialIds.Count);
            for (int i = 0; i < initialIds.Count; ++i)
                cellToFaces[initialIds[i]] = new List<int>();
            for (int fi = 0; fi < st.Faces.Count; ++fi) {
                WorkFace f = st.Faces[fi];
                if (f.BackCell > 0 && cellToFaces.TryGetValue(f.BackCell, out List<int> bl)) bl.Add(fi);
                if (f.FrontCell > 0 && cellToFaces.TryGetValue(f.FrontCell, out List<int> fl)) fl.Add(fi);
            }

            var faceNewBack = new int[st.Faces.Count];
            var faceNewFront = new int[st.Faces.Count];
            for (int i = 0; i < st.Faces.Count; ++i) {
                faceNewBack[i] = -1;
                faceNewFront[i] = -1;
            }

            var finalCellMaterials = new List<int>();
            var finalCellShellCounts = new List<int>();

            for (int ci = 0; ci < initialIds.Count; ++ci) {
                if ((ci & 63) == 0 && cancellation.IsCancellationRequested) {
                    failStatus = PolyhedralMesherStatus.Cancelled;
                    error = "operation was cancelled";
                    return null;
                }
                int oldId = initialIds[ci];
                int matId = st.CellMaterials[oldId];
                List<int> flist = cellToFaces[oldId];
                if (flist.Count == 0) continue;

                int nf = flist.Count;
                var parent = new int[nf];
                for (int i = 0; i < nf; ++i) parent[i] = i;

                // Group incident faces per undirected cell edge; pair manifold (deg 2) directly and
                // radially pair non-manifold edges (deg > 2) using exact BigInteger angular order around +E.
                var edgeFaces = new Dictionary<long, List<EdgeIncidentFace>>(EdgeKeyComparer.Instance);
                var edgeKeys = new List<long>();
                for (int i = 0; i < nf; ++i) {
                    WorkFace f = st.Faces[flist[i]];
                    bool rev = f.BackCell != oldId;
                    int loopCount = 1 + f.HoleLoops.Length;
                    for (int li = 0; li < loopCount; ++li) {
                        int[] loop = li == 0 ? f.OuterLoop : f.HoleLoops[li - 1];
                        int n = loop.Length;
                        for (int k = 0; k < n; ++k) {
                            int a = rev ? loop[(k + 1) % n] : loop[k];
                            int b = rev ? loop[k] : loop[(k + 1) % n];
                            int dir = a < b ? +1 : -1;
                            long ek = UndirectedEdgeKey(a, b);
                            if (!edgeFaces.TryGetValue(ek, out List<EdgeIncidentFace> inc)) {
                                inc = new List<EdgeIncidentFace>(2);
                                edgeFaces[ek] = inc;
                                edgeKeys.Add(ek);
                            }
                            inc.Add(new EdgeIncidentFace(i, dir));
                        }
                    }
                }

                for (int eki = 0; eki < edgeKeys.Count; ++eki) {
                    long ek = edgeKeys[eki];
                    List<EdgeIncidentFace> inc = edgeFaces[ek];
                    if (inc.Count == 2) {
                        UfUnion(parent, inc[0].LocalFaceIdx, inc[1].LocalFaceIdx);
                    } else if (inc.Count > 2) {
                        PairNonManifoldCellEdgeExact(compactExact, st.Faces, flist, oldId, ek, inc, parent);
                    }
                }

                var compMap = new Dictionary<int, List<int>>();
                var compRoots = new List<int>();
                for (int i = 0; i < nf; ++i) {
                    int r = UfFind(parent, i);
                    if (!compMap.TryGetValue(r, out List<int> list)) {
                        list = new List<int>();
                        compMap[r] = list;
                        compRoots.Add(r);
                    }
                    list.Add(i);
                }
                compRoots.Sort();

                if (compRoots.Count == 1) {
                    if (finalCellMaterials.Count >= maxCells) {
                        failStatus = PolyhedralMesherStatus.BudgetExceeded;
                        error = "Finalized cell count exceeds MaxCells.";
                        return null;
                    }
                    int newCid = finalCellMaterials.Count;
                    finalCellMaterials.Add(matId);
                    finalCellShellCounts.Add(1);
                    AssignShellFaces(st.Faces, flist, compMap[compRoots[0]], oldId, newCid, faceNewBack, faceNewFront);
                } else {
                    var posShells = new List<ShellComponent>();
                    var negShells = new List<ShellComponent>();

                    for (int ri = 0; ri < compRoots.Count; ++ri) {
                        int root = compRoots[ri];
                        List<int> localIndices = compMap[root];
                        ExactRational vol6 = ComputeShellExactVol6(compactExact, st.Faces, flist, localIndices, oldId);
                        var comp = new ShellComponent(root, localIndices, vol6);
                        if (vol6.Sign > 0) posShells.Add(comp);
                        else if (vol6.Sign < 0) negShells.Add(comp);
                        else {
                            error = "Zero-volume shell encountered during cell assembly.";
                            return null;
                        }
                    }

                    var posCellIds = new int[posShells.Count];
                    for (int pi = 0; pi < posShells.Count; ++pi) {
                        if (finalCellMaterials.Count >= maxCells) {
                            failStatus = PolyhedralMesherStatus.BudgetExceeded;
                            error = "Finalized cell count exceeds MaxCells.";
                            return null;
                        }
                        int newCid = finalCellMaterials.Count;
                        posCellIds[pi] = newCid;
                        finalCellMaterials.Add(matId);
                        finalCellShellCounts.Add(1);
                        AssignShellFaces(st.Faces, flist, posShells[pi].LocalFaceIndices, oldId, newCid, faceNewBack, faceNewFront);
                    }

                    // Attach each negative cavity shell to the smallest-volume positive shell enclosing it (exact +X ray test).
                    for (int ni = 0; ni < negShells.Count; ++ni) {
                        ShellComponent neg = negShells[ni];
                        int bestPi = -1;
                        for (int pi = 0; pi < posShells.Count; ++pi) {
                            if (!IsShellInsideShellExact(compactExact, st.Faces, flist, neg.LocalFaceIndices, posShells[pi].LocalFaceIndices, oldId))
                                continue;
                            if (bestPi < 0 || posShells[pi].Vol6.CompareTo(posShells[bestPi].Vol6) < 0)
                                bestPi = pi;
                        }
                        if (bestPi < 0 || posCellIds.Length == 0) {
                            error = "Negative cavity shell is not enclosed by any positive shell.";
                            return null;
                        }
                        int targetCid = posCellIds[bestPi];
                        finalCellShellCounts[targetCid]++;
                        AssignShellFaces(st.Faces, flist, neg.LocalFaceIndices, oldId, targetCid, faceNewBack, faceNewFront);
                    }
                }
            }

            // 3. Build canonical PolyhedralFace array (OwnerCell >= 0, NeighborCell == -1 or NeighborCell > OwnerCell).
            int totalCells = finalCellMaterials.Count;
            var polyFaces = new PolyhedralFace[st.Faces.Count];
            var cellFaceIdsList = new List<int>[totalCells];
            var cellFaceRevList = new List<bool>[totalCells];
            for (int ci = 0; ci < totalCells; ++ci) {
                cellFaceIdsList[ci] = new List<int>();
                cellFaceRevList[ci] = new List<bool>();
            }

            for (int fi = 0; fi < st.Faces.Count; ++fi) {
                WorkFace wf = st.Faces[fi];
                int back = faceNewBack[fi];
                int front = faceNewFront[fi];
                if (back < 0 && front < 0) {
                    error = "Face has no assigned owner or neighbor cell.";
                    return null;
                }
                int[] outer = wf.OuterLoop;
                int[][] holes = wf.HoleLoops;
                ExactPlaneKey plane = wf.Plane;

                // Canonical OpenFOAM orientation:
                // - Boundary face: OwnerCell >= 0, NeighborCell = -1 (outward normal to void).
                // - Internal face: 0 <= OwnerCell < NeighborCell (outward normal from OwnerCell to NeighborCell).
                bool flip = false;
                if (back < 0 && front >= 0) {
                    flip = true;
                } else if (back >= 0 && front >= 0 && back > front) {
                    flip = true;
                }

                int owner = flip ? front : back;
                int neighbor = flip ? back : front;
                if (flip) {
                    outer = ReverseLoop(outer);
                    if (holes.Length > 0) {
                        var revHoles = new int[holes.Length][];
                        for (int h = 0; h < holes.Length; ++h)
                            revHoles[h] = ReverseLoop(holes[h]);
                        holes = revHoles;
                    }
                    plane = plane.Flipped();
                }

                polyFaces[fi] = new PolyhedralFace(fi, owner, neighbor, outer, holes, plane);
                cellFaceIdsList[owner].Add(fi);
                cellFaceRevList[owner].Add(false);
                if (neighbor >= 0) {
                    cellFaceIdsList[neighbor].Add(fi);
                    cellFaceRevList[neighbor].Add(true);
                }
            }

            // 4. Convert exact vertices to correctly rounded world-space doubles.
            var worldVerts = new Vector3d[compactExact.Count];
            for (int i = 0; i < compactExact.Count; ++i)
                worldVerts[i] = compactExact[i].ToVector3d(st.ScaleExponent);

            // 5. Build PolyhedralCell array with exact volume, convexity, star-shapedness, and pure-hex tags.
            // Precompute exact 6*V divergence contribution once per shared face (reused with opposite sign by NeighborCell).
            var faceVol6 = new ExactRational[polyFaces.Length];
            for (int fi = 0; fi < polyFaces.Length; ++fi) {
                PolyhedralFace pf = polyFaces[fi];
                faceVol6[fi] = ComputeFaceVol6Term(compactExact, pf.OuterLoop, pf.HoleLoops, reversed: false);
            }

            var polyCells = new PolyhedralCell[totalCells];
            var cellVolTerms = new List<ExactRational>(16);
            for (int ci = 0; ci < totalCells; ++ci) {
                if ((ci & 63) == 0 && cancellation.IsCancellationRequested) {
                    failStatus = PolyhedralMesherStatus.Cancelled;
                    error = "operation was cancelled";
                    return null;
                }
                int[] fids = cellFaceIdsList[ci].ToArray();
                bool[] frev = cellFaceRevList[ci].ToArray();
                int shellCount = finalCellShellCounts[ci];

                cellVolTerms.Clear();
                for (int k = 0; k < fids.Length; ++k) {
                    ExactRational fv = faceVol6[fids[k]];
                    if (fv.Sign != 0)
                        cellVolTerms.Add(frev[k] ? (ExactRational.Zero - fv) : fv);
                }
                ExactRational vol6 = ExactRational.Sum(cellVolTerms);
                double vol = vol6.Sign == 0 ? 0.0 : ExactPoint3.ToDouble(vol6.Num, vol6.Den * 6, 3 * st.ScaleExponent);
                double area = ComputeCellSurfaceArea(worldVerts, polyFaces, fids);

                Vector3d centroid = ComputeCellVertexStats(compactExact, worldVerts, polyFaces, fids,
                    out int distinctVertCount, out bool anyHole, out bool allQuadsNoCollinear);

                bool isConvex = shellCount == 1 && !anyHole && vol6.Sign > 0 &&
                    CheckCellConvexExact(compactExact, polyFaces, fids, frev, ref st.ConvexCheckEdgeVisitCount);
                bool isStarShaped = isConvex;
                if (!isStarShaped && shellCount == 1 &&
                    !(double.IsNaN(centroid.x) || double.IsInfinity(centroid.x) ||
                      double.IsNaN(centroid.y) || double.IsInfinity(centroid.y) ||
                      double.IsNaN(centroid.z) || double.IsInfinity(centroid.z))) {
                    ExactPoint3 dyadicCenter = WorldDoubleToExactPoint(centroid, st.ScaleExponent);
                    isStarShaped = CheckPointStrictlyInsideCellExact(dyadicCenter, polyFaces, fids, frev);
                }
                bool isPureHex = isConvex && fids.Length == 6 && distinctVertCount == 8 && allQuadsNoCollinear;

                polyCells[ci] = new PolyhedralCell(
                    ci, finalCellMaterials[ci], fids, frev, shellCount,
                    vol6, vol, area, centroid, isPureHex, isConvex, isStarShaped);
            }

            return new PolyhedralMesh3(st.ScaleExponent, compactExact.ToArray(), worldVerts, polyFaces, polyCells);
        }

        sealed class ShellComponent
        {
            public readonly int Root;
            public readonly List<int> LocalFaceIndices;
            public readonly ExactRational Vol6;
            public ShellComponent(int root, List<int> localFaceIndices, ExactRational vol6)
            {
                Root = root; LocalFaceIndices = localFaceIndices; Vol6 = vol6;
            }
        }

        static void MarkLoopUsed(int[] loop, bool[] used)
        {
            for (int i = 0; i < loop.Length; ++i) used[loop[i]] = true;
        }

        static void RemapLoop(int[] loop, int[] remap)
        {
            for (int i = 0; i < loop.Length; ++i) loop[i] = remap[loop[i]];
        }

        static int[] ReverseLoop(int[] loop)
        {
            int n = loop.Length;
            var rev = new int[n];
            for (int i = 0; i < n; ++i) rev[i] = loop[n - 1 - i];
            return rev;
        }

        static int UfFind(int[] p, int x)
        {
            while (p[x] != x) {
                p[x] = p[p[x]];
                x = p[x];
            }
            return x;
        }

        static void UfUnion(int[] p, int a, int b)
        {
            a = UfFind(p, a);
            b = UfFind(p, b);
            if (a == b) return;
            if (a < b) p[b] = a; else p[a] = b;
        }

        static void PairNonManifoldCellEdgeExact(
            List<ExactPoint3> verts,
            List<WorkFace> faces,
            List<int> flist,
            int oldId,
            long edgeKey,
            List<EdgeIncidentFace> inc,
            int[] parent)
        {
            int u = (int)(edgeKey >> 32);
            int v = (int)(edgeKey & 0xFFFFFFFFL);
            ExactPoint3 pu = verts[u];
            ExactPoint3 pv = verts[v];
            BigInteger ex = pv.X * pu.W - pu.X * pv.W;
            BigInteger ey = pv.Y * pu.W - pu.Y * pv.W;
            BigInteger ez = pv.Z * pu.W - pu.Z * pv.W;

            int m = inc.Count;
            var tx = new BigInteger[m];
            var ty = new BigInteger[m];
            var tz = new BigInteger[m];
            for (int i = 0; i < m; ++i) {
                WorkFace f = faces[flist[inc[i].LocalFaceIdx]];
                bool rev = f.BackCell != oldId;
                BigInteger nx = rev ? -f.Plane.NX : f.Plane.NX;
                BigInteger ny = rev ? -f.Plane.NY : f.Plane.NY;
                BigInteger nz = rev ? -f.Plane.NZ : f.Plane.NZ;
                BigInteger dex = inc[i].Dir > 0 ? ex : -ex;
                BigInteger dey = inc[i].Dir > 0 ? ey : -ey;
                BigInteger dez = inc[i].Dir > 0 ? ez : -ez;
                // Inward face half-plane tangent T = N_out x (dir * E).
                tx[i] = ny * dez - nz * dey;
                ty[i] = nz * dex - nx * dez;
                tz[i] = nx * dey - ny * dex;
            }

            // Right-handed orthogonal basis (R, Q) perpendicular to +E:
            // R = T[0], Q = E x R (90 deg CCW from R around +E).
            BigInteger rx = tx[0], ry = ty[0], rz = tz[0];
            BigInteger qx = ey * rz - ez * ry;
            BigInteger qy = ez * rx - ex * rz;
            BigInteger qz = ex * ry - ey * rx;

            var px = new BigInteger[m];
            var py = new BigInteger[m];
            var half = new int[m];
            var order = new int[m];
            for (int i = 0; i < m; ++i) {
                order[i] = i;
                BigInteger x = tx[i] * rx + ty[i] * ry + tz[i] * rz;
                BigInteger y = tx[i] * qx + ty[i] * qy + tz[i] * qz;
                px[i] = x;
                py[i] = y;
                half[i] = (y.Sign > 0 || (y.Sign == 0 && x.Sign > 0)) ? 0 : 1;
            }

            Array.Sort(order, (a, b) => {
                if (half[a] != half[b]) return half[a].CompareTo(half[b]);
                int cross = (px[a] * py[b] - py[a] * px[b]).Sign;
                if (cross != 0) return -cross;
                return inc[a].LocalFaceIdx.CompareTo(inc[b].LocalFaceIdx);
            });

            // Walking CCW around +E, E x T = dir * |E|^2 * N_out.
            // Each solid wedge begins at dir == -1 and ends at the next CCW dir == +1 face.
            for (int k = 0; k < m; ++k) {
                EdgeIncidentFace cur = inc[order[k]];
                EdgeIncidentFace nxt = inc[order[(k + 1) % m]];
                if (cur.Dir < 0 && nxt.Dir > 0)
                    UfUnion(parent, cur.LocalFaceIdx, nxt.LocalFaceIdx);
            }
        }

        static void AssignShellFaces(
            List<WorkFace> faces, List<int> flist, List<int> localIndices,
            int oldId, int newCid, int[] faceNewBack, int[] faceNewFront)
        {
            for (int i = 0; i < localIndices.Count; ++i) {
                int fi = flist[localIndices[i]];
                if (faces[fi].BackCell == oldId) faceNewBack[fi] = newCid;
                if (faces[fi].FrontCell == oldId) faceNewFront[fi] = newCid;
            }
        }

        static ExactRational ComputeFaceVol6Term(List<ExactPoint3> verts, int[] outerLoop, int[][] holeLoops, bool reversed)
        {
            ExactPoint3 p0 = verts[outerLoop[0]];
            int loopCount = 1 + holeLoops.Length;
            var terms = new List<ExactRational>(outerLoop.Length);
            for (int li = 0; li < loopCount; ++li) {
                int[] loop = li == 0 ? outerLoop : holeLoops[li - 1];
                int n = loop.Length;
                for (int k = 0; k < n; ++k) {
                    int ia = reversed ? loop[(k + 1) % n] : loop[k];
                    int ib = reversed ? loop[k] : loop[(k + 1) % n];
                    if (ia == outerLoop[0] || ib == outerLoop[0]) continue;
                    ExactPoint3 pa = verts[ia];
                    ExactPoint3 pb = verts[ib];
                    BigInteger det = ExactPoint3.Det3(p0.X, p0.Y, p0.Z, pa.X, pa.Y, pa.Z, pb.X, pb.Y, pb.Z);
                    if (!det.IsZero)
                        terms.Add(ExactRational.Create(det, p0.W * pa.W * pb.W));
                }
            }
            return ExactRational.Sum(terms);
        }

        static ExactRational ComputeShellExactVol6(
            List<ExactPoint3> verts, List<WorkFace> faces, List<int> flist, List<int> localIndices, int cellId)
        {
            var terms = new List<ExactRational>(localIndices.Count);
            for (int i = 0; i < localIndices.Count; ++i) {
                WorkFace f = faces[flist[localIndices[i]]];
                bool rev = f.BackCell != cellId;
                ExactRational term = ComputeFaceVol6Term(verts, f.OuterLoop, f.HoleLoops, rev);
                if (term.Sign != 0)
                    terms.Add(term);
            }
            return ExactRational.Sum(terms);
        }

        static bool IsShellInsideShellExact(
            List<ExactPoint3> verts, List<WorkFace> faces, List<int> flist,
            List<int> innerLocal, List<int> outerLocal, int cellId)
        {
            // Collect all vertices of outer shell (outer loops and hole loops) and prefer a sample vertex not shared with outer.
            var outerVerts = new HashSet<int>();
            for (int i = 0; i < outerLocal.Count; ++i) {
                WorkFace f = faces[flist[outerLocal[i]]];
                for (int k = 0; k < f.OuterLoop.Length; ++k) outerVerts.Add(f.OuterLoop[k]);
                for (int h = 0; h < f.HoleLoops.Length; ++h) {
                    int[] hole = f.HoleLoops[h];
                    for (int k = 0; k < hole.Length; ++k) outerVerts.Add(hole[k]);
                }
            }

            ExactPoint3 sample = verts[faces[flist[innerLocal[0]]].OuterLoop[0]];
            bool foundStrict = false;
            for (int i = 0; i < innerLocal.Count && !foundStrict; ++i) {
                WorkFace f = faces[flist[innerLocal[i]]];
                for (int k = 0; k < f.OuterLoop.Length; ++k) {
                    int vid = f.OuterLoop[k];
                    if (!outerVerts.Contains(vid)) {
                        sample = verts[vid];
                        foundStrict = true;
                        break;
                    }
                }
            }

            // Exact +X ray parity against outer shell using infinitesimally shifted ray (sample.y + eps, sample.z + eps^2).
            int crossings = 0;
            for (int i = 0; i < outerLocal.Count; ++i) {
                WorkFace f = faces[flist[outerLocal[i]]];
                if (f.Plane.NX.IsZero) continue; // vertical face parallel to +X ray

                // Check if (sample.y + eps, sample.z + eps^2) lies in 2D (y, z) projection of face f.
                bool inFace = PointInLoop2DExact(sample, verts, f.OuterLoop, 1, 2);
                for (int h = 0; h < f.HoleLoops.Length; ++h) {
                    if (PointInLoop2DExact(sample, verts, f.HoleLoops[h], 1, 2))
                        inFace = !inFace;
                }
                if (!inFace) continue;

                // Evaluate x_plane at (sample.Y/W + eps, sample.Z/W + eps^2):
                // NX * (x_plane - sx/sw) = (D*sw - NX*sx - NY*sy - NZ*sz)/sw - NY*eps - NZ*eps^2
                BigInteger rhs = f.Plane.D * sample.W - f.Plane.NX * sample.X - f.Plane.NY * sample.Y - f.Plane.NZ * sample.Z;
                int xDiffSign;
                if (!rhs.IsZero) {
                    xDiffSign = rhs.Sign * f.Plane.NX.Sign;
                } else if (!f.Plane.NY.IsZero) {
                    xDiffSign = -f.Plane.NY.Sign * f.Plane.NX.Sign;
                } else if (!f.Plane.NZ.IsZero) {
                    xDiffSign = -f.Plane.NZ.Sign * f.Plane.NX.Sign;
                } else {
                    xDiffSign = 0;
                }
                if (xDiffSign > 0)
                    crossings++;
            }
            return (crossings & 1) == 1;
        }

        static double ComputeCellSurfaceArea(Vector3d[] worldVerts, PolyhedralFace[] faces, int[] fids)
        {
            double total = 0.0;
            for (int i = 0; i < fids.Length; ++i) {
                PolyhedralFace f = faces[fids[i]];
                Vector3d p0 = worldVerts[f.OuterLoop[0]];
                double maxDiff = 0.0;
                int loopCount = 1 + f.HoleLoops.Length;
                for (int li = 0; li < loopCount; ++li) {
                    int[] loop = li == 0 ? f.OuterLoop : f.HoleLoops[li - 1];
                    for (int k = 0; k < loop.Length; ++k) {
                        Vector3d d = worldVerts[loop[k]] - p0;
                        double ax = Math.Abs(d.x);
                        double ay = Math.Abs(d.y);
                        double az = Math.Abs(d.z);
                        double m = ax > ay ? ax : ay;
                        if (az > m) m = az;
                        if (m > maxDiff) maxDiff = m;
                    }
                }
                if (!(maxDiff > 0.0) || double.IsInfinity(maxDiff))
                    continue;

                // Power-of-two scale differences before cross product to avoid underflow on 2^-200 or overflow on 2^200.
                int shift = -ExactMeshBoolean.ilogb_pos(maxDiff);
                Vector3d vecArea = Vector3d.Zero;
                for (int li = 0; li < loopCount; ++li) {
                    int[] loop = li == 0 ? f.OuterLoop : f.HoleLoops[li - 1];
                    int n = loop.Length;
                    for (int k = 0; k < n; ++k) {
                        Vector3d da = worldVerts[loop[k]] - p0;
                        Vector3d db = worldVerts[loop[(k + 1) % n]] - p0;
                        var a = new Vector3d(
                            ExactMeshBoolean.ldexp_exact(da.x, shift),
                            ExactMeshBoolean.ldexp_exact(da.y, shift),
                            ExactMeshBoolean.ldexp_exact(da.z, shift));
                        var b = new Vector3d(
                            ExactMeshBoolean.ldexp_exact(db.x, shift),
                            ExactMeshBoolean.ldexp_exact(db.y, shift),
                            ExactMeshBoolean.ldexp_exact(db.z, shift));
                        vecArea += a.Cross(b);
                    }
                }
                double scaledArea = 0.5 * vecArea.Length;
                total += ExactMeshBoolean.ldexp_exact(scaledArea, -2 * shift);
            }
            return total;
        }

        static Vector3d ComputeCellVertexStats(
            List<ExactPoint3> exactVerts, Vector3d[] worldVerts, PolyhedralFace[] faces, int[] fids,
            out int distinctVertCount, out bool anyHole, out bool allQuadsNoCollinear)
        {
            anyHole = false;
            allQuadsNoCollinear = true;
            var vertSet = new HashSet<int>();
            var vertList = new List<int>();

            for (int i = 0; i < fids.Length; ++i) {
                PolyhedralFace f = faces[fids[i]];
                if (f.HoleLoops.Length > 0) {
                    anyHole = true;
                    allQuadsNoCollinear = false;
                }
                if (f.OuterLoop.Length != 4)
                    allQuadsNoCollinear = false;
                else if (allQuadsNoCollinear) {
                    for (int k = 0; k < 4; ++k) {
                        if (PolyhedralMesh3.AreCollinearExact(
                            exactVerts[f.OuterLoop[(k + 3) & 3]],
                            exactVerts[f.OuterLoop[k]],
                            exactVerts[f.OuterLoop[(k + 1) & 3]])) {
                            allQuadsNoCollinear = false;
                            break;
                        }
                    }
                }
                int loopCount = 1 + f.HoleLoops.Length;
                for (int li = 0; li < loopCount; ++li) {
                    int[] loop = li == 0 ? f.OuterLoop : f.HoleLoops[li - 1];
                    for (int k = 0; k < loop.Length; ++k) {
                        if (vertSet.Add(loop[k]))
                            vertList.Add(loop[k]);
                    }
                }
            }

            distinctVertCount = vertList.Count;
            if (distinctVertCount == 0)
                return Vector3d.Zero;

            vertList.Sort();
            double invN = 1.0 / distinctVertCount;
            double cx = 0.0, cy = 0.0, cz = 0.0;
            for (int i = 0; i < vertList.Count; ++i) {
                Vector3d p = worldVerts[vertList[i]];
                cx += p.x * invN;
                cy += p.y * invN;
                cz += p.z * invN;
            }
            return new Vector3d(cx, cy, cz);
        }

        static ExactPoint3 WorldDoubleToExactPoint(Vector3d p, int scaleExp)
        {
            CoordToExact(p.x, scaleExp, out BigInteger nx, out int sx);
            CoordToExact(p.y, scaleExp, out BigInteger ny, out int sy);
            CoordToExact(p.z, scaleExp, out BigInteger nz, out int sz);
            int maxShift = Math.Max(sx, Math.Max(sy, sz));
            if (maxShift > sx) nx <<= (maxShift - sx);
            if (maxShift > sy) ny <<= (maxShift - sy);
            if (maxShift > sz) nz <<= (maxShift - sz);
            BigInteger w = BigInteger.One << maxShift;
            return ExactPoint3.Create(nx, ny, nz, w);
        }

        static void CoordToExact(double v, int scaleExp, out BigInteger num, out int denShift)
        {
            if (v == 0.0) {
                num = BigInteger.Zero;
                denShift = 0;
                return;
            }
            ExactPoint3.Decompose(v, out BigInteger m, out int e);
            int diff = e - scaleExp;
            if (diff >= 0) {
                num = m << diff;
                denShift = 0;
            } else {
                num = m;
                denShift = -diff;
            }
        }

        /// <summary>
        /// Exact O(E) global convexity certificate for an embedded, positively oriented polyhedral cell shell.
        /// By Tietze (1928) / van Heijenoort (1952) / Mehlhorn et al. (1999), an embedded closed connected
        /// vertex-and-edge-manifold genus-0 polyhedral surface (chi = V - E + F = 2 with connected face-edge dual
        /// graph) whose every shared edge has dihedral angle &lt;= pi (verified via exact triple product
        /// n_A . (d_A x n_B) &lt; 0 for non-coplanar faces and planeA == planeB for coplanar faces) is globally convex,
        /// even when coplanar faces are partitioned into non-convex 2D sub-polygons along material interfaces.
        /// </summary>
        internal static bool CheckCellConvexExact(
            List<ExactPoint3> exactVerts, PolyhedralFace[] faces, int[] fids, bool[] frev, ref long edgeVisitCount)
        {
            int faceCount = fids.Length;
            if (faceCount < 4) return false;

            var planes = new ExactPlaneKey[faceCount];
            for (int i = 0; i < faceCount; ++i) {
                ExactPlaneKey basePlane = faces[fids[i]].ExactPlane;
                planes[i] = frev[i] ? basePlane.Flipped() : basePlane;
            }

            // Pair every undirected cell edge in O(E), check opposite outward half-edge directions, verify dihedral
            // angle <= pi via exact BigInteger triple product n_A . (d_A x n_B), and build the flat face-edge dual graph.
            var vertSet = new HashSet<int>();
            var edgeFirst = new Dictionary<EdgeKey, int>(faceCount * 2);
            var adjHead = new int[faceCount];
            for (int i = 0; i < faceCount; ++i)
                adjHead[i] = -1;
            var adjTo = new List<int>(faceCount * 3);
            var adjNext = new List<int>(faceCount * 3);

            int uniqueEdges = 0;

            for (int i = 0; i < faceCount; ++i) {
                int[] loop = faces[fids[i]].OuterLoop;
                int n = loop.Length;
                if (n < 3) return false;
                bool rev = frev[i];
                for (int k = 0; k < n; ++k) {
                    int u = rev ? loop[(k + 1) % n] : loop[k];
                    int v = rev ? loop[k] : loop[(k + 1) % n];
                    if (u == v) return false;
                    vertSet.Add(u);

                    bool fwd = u < v;
                    EdgeKey ek = fwd ? new EdgeKey(u, v) : new EdgeKey(v, u);
                    int encoded = fwd ? (i + 1) : -(i + 1);

                    if (!edgeFirst.TryGetValue(ek, out int prevEnc)) {
                        edgeFirst[ek] = encoded;
                        uniqueEdges++;
                    } else {
                        if (prevEnc == 0)
                            return false; // >2 faces on one cell edge (non-manifold)
                        if ((prevEnc > 0) == (encoded > 0))
                            return false; // same outward half-edge direction (inconsistent orientation)

                        int firstLocal = prevEnc > 0 ? (prevEnc - 1) : (-prevEnc - 1);
                        if (firstLocal == i)
                            return false; // face meets itself along an edge

                        edgeFirst[ek] = 0;
                        edgeVisitCount++;

                        ExactPlaneKey planeA = planes[firstLocal];
                        ExactPlaneKey planeB = planes[i];
                        if (!planeA.Equals(planeB)) {
                            // Face i traverses u -> v, so firstLocal traverses d = v -> u (opposite sign -> pu - pv).
                            // Inward tangent of face i from edge is w_B = d x n_B; dihedral < pi iff n_A . w_B < 0.
                            // Opposite coplanar folds (n_A == -n_B) also yield dihedral == 0 and are rejected here.
                            ExactPoint3 pu = exactVerts[u];
                            ExactPoint3 pv = exactVerts[v];
                            BigInteger dx = pu.X * pv.W - pv.X * pu.W;
                            BigInteger dy = pu.Y * pv.W - pv.Y * pu.W;
                            BigInteger dz = pu.Z * pv.W - pv.Z * pu.W;
                            BigInteger wx = dy * planeB.NZ - dz * planeB.NY;
                            BigInteger wy = dz * planeB.NX - dx * planeB.NZ;
                            BigInteger wz = dx * planeB.NY - dy * planeB.NX;
                            BigInteger dihedral = planeA.NX * wx + planeA.NY * wy + planeA.NZ * wz;
                            if (dihedral.Sign >= 0)
                                return false; // > 0: strictly reflex dihedral; == 0: degenerate/parallel/coplanar fold
                        }

                        int eIdx1 = adjTo.Count;
                        adjTo.Add(i);
                        adjNext.Add(adjHead[firstLocal]);
                        adjHead[firstLocal] = eIdx1;

                        int eIdx2 = adjTo.Count;
                        adjTo.Add(firstLocal);
                        adjNext.Add(adjHead[i]);
                        adjHead[i] = eIdx2;
                    }
                }
            }

            // Verify face-edge dual graph is connected (k == 1; FinalizeMesh already guarantees shellCount == 1 in
            // production, while keeping CheckCellConvexExact standalone for direct unit tests).
            // Together with edge-manifoldness (<= 2 oppositely oriented faces per edge) and chi == 2:
            // any connected orientable surface with b >= 1 unpaired boundary loops has V - E + F <= 2 - 2g - b <= 1 < 2
            // (vertex pinches only reduce V), so chi == 2 simultaneously forces b = 0 (closed), g = 0, and c(v) = 1.
            var visited = new bool[faceCount];
            var stack = new int[faceCount];
            int sp = 0;
            visited[0] = true;
            stack[sp++] = 0;
            int visitedCount = 1;
            while (sp > 0) {
                int cur = stack[--sp];
                for (int e = adjHead[cur]; e >= 0; e = adjNext[e]) {
                    int nb = adjTo[e];
                    if (!visited[nb]) {
                        visited[nb] = true;
                        stack[sp++] = nb;
                        visitedCount++;
                    }
                }
            }
            if (visitedCount != faceCount)
                return false;

            return vertSet.Count - uniqueEdges + faceCount == 2;
        }

        static bool CheckPointStrictlyInsideCellExact(
            ExactPoint3 pt, PolyhedralFace[] faces, int[] fids, bool[] frev)
        {
            for (int i = 0; i < fids.Length; ++i) {
                ExactPlaneKey plane = frev[i] ? faces[fids[i]].ExactPlane.Flipped() : faces[fids[i]].ExactPlane;
                if (plane.SignedEval(pt).Sign >= 0)
                    return false;
            }
            return true;
        }
    }
}
