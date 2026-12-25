// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Numerics;
using System.Threading;

// PolyhedralCutCellMesher: this file holds the options, Compute() and the shared data types. Further parts:
//   PolyhedralCutCellMesher.Setup.cs: exact initialization from the partition, grid coordinates and the volume check
//   PolyhedralCutCellMesher.Slicing.cs: exact plane slicing of the polyhedral cells
//   PolyhedralCutCellMesher.Loops.cs: exact 2D loop extraction and coplanar face merging
//   PolyhedralCutCellMesher.Finalize.cs: shells and cavities, the output mesh, cell statistics and the convexity check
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
    public sealed partial class PolyhedralCutCellMesher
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
    }
}
