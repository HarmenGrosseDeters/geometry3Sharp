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
        /// <summary>Output polyhedral complex failed exact topological or geometric verification.</summary>
        TopologyError = 5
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
    /// polyhedral cells and small cut-cell volume ratios near sharp interfaces; <see cref="OctreeMaxDepth"/> is capped
    /// at 10 and <see cref="GridResolution"/> per axis at 1024 (at most 1,000,000 grid cells).
    /// </remarks>
    public sealed class PolyhedralCutCellMesher
    {
        readonly ExactMeshPartition externalPartition;
        readonly IReadOnlyList<DMesh3> inputs;

        /// <summary>Spatial cutting mode (default <see cref="PolyhedralCutMode.UniformGrid"/>).</summary>
        public PolyhedralCutMode CutMode { get; set; } = PolyhedralCutMode.UniformGrid;

        /// <summary>Grid resolution <c>(Nx, Ny, Nz)</c> when <see cref="CutMode"/> is <see cref="PolyhedralCutMode.UniformGrid"/> (default <c>4x4x4</c>).</summary>
        public Index3i GridResolution { get; set; } = new Index3i(4, 4, 4);

        /// <summary>Minimum uniform octree refinement depth when <see cref="CutMode"/> is <see cref="PolyhedralCutMode.AdaptiveOctree"/> (default <c>1</c>).</summary>
        public int OctreeMinDepth { get; set; } = 1;

        /// <summary>Maximum adaptive octree refinement depth on interface/boundary cells (default <c>3</c>).</summary>
        public int OctreeMaxDepth { get; set; } = 3;

        /// <summary>Exact rational cutting planes used when <see cref="CutMode"/> is <see cref="PolyhedralCutMode.CustomPlanes"/>.</summary>
        public IReadOnlyList<RationalPlane> CustomPlanes { get; set; }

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
                    return Fail(PolyhedralMesherStatus.PartitionFailed,
                        $"ExactMeshPartition failed ({part.Status}): {part.Error}");
                }
            } else if (part.Status == PartitionStatus.NotComputed) {
                part.Cancellation = Cancellation;
                if (!part.Compute()) {
                    Partition = part;
                    if (part.Status == PartitionStatus.Cancelled)
                        return Fail(PolyhedralMesherStatus.Cancelled, part.Error ?? "partition cancelled");
                    return Fail(PolyhedralMesherStatus.PartitionFailed,
                        $"ExactMeshPartition failed ({part.Status}): {part.Error}");
                }
            } else if (part.Status != PartitionStatus.Success) {
                Partition = part;
                return Fail(PolyhedralMesherStatus.PartitionFailed,
                    $"Precomputed ExactMeshPartition is not in Success state ({part.Status}): {part.Error}");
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
                Metrics.WallMs = sw.Elapsed.TotalMilliseconds;
                Status = PolyhedralMesherStatus.Success;
                return true;
            }

            if (Cancellation.IsCancellationRequested)
                return Fail(PolyhedralMesherStatus.Cancelled, "operation was cancelled");

            // 1. Initialize exact rational state from ExactMeshPartition.Complex on a common power-of-two integer grid.
            SliceState state = InitFromPartition(part, out string initError);
            if (state == null)
                return Fail(PolyhedralMesherStatus.PartitionFailed, initError ?? "Failed to initialize exact state from partition complex");
            if (state.Faces.Count == 0) {
                Result = new PolyhedralMesh3(state.ScaleExponent, new ExactPoint3[0], new Vector3d[0], new PolyhedralFace[0], new PolyhedralCell[0]);
                Metrics = Result.ComputeMetrics(part.ExactMaterialVolumes, null);
                sw.Stop();
                Metrics.WallMs = sw.Elapsed.TotalMilliseconds;
                Status = PolyhedralMesherStatus.Success;
                return true;
            }
            if (MergeCoplanarFaces)
                MergeCoplanarWorkFaces(state);

            ExactBox3 rootBox = ComputeExactBounds(state.ExactVertices);
            double? gridCellVol = null;

            // 2. Apply exact symbolic plane slicing according to CutMode.
            if (CutMode == PolyhedralCutMode.UniformGrid) {
                int nx = GridResolution.a, ny = GridResolution.b, nz = GridResolution.c;
                gridCellVol = ComputeUniformGridCellVolume(rootBox, nx, ny, nz, state.ScaleExponent);

                for (int i = 1; i < nx; ++i) {
                    if (Cancellation.IsCancellationRequested)
                        return Fail(PolyhedralMesherStatus.Cancelled, "operation was cancelled");
                    ExactRational planePos = InterpolateExact(rootBox.MinX, rootBox.MaxX, i, nx);
                    SliceCellsExact(state, null, 0, planePos.Num, planePos.Den, out _, out _);
                }
                for (int j = 1; j < ny; ++j) {
                    if (Cancellation.IsCancellationRequested)
                        return Fail(PolyhedralMesherStatus.Cancelled, "operation was cancelled");
                    ExactRational planePos = InterpolateExact(rootBox.MinY, rootBox.MaxY, j, ny);
                    SliceCellsExact(state, null, 1, planePos.Num, planePos.Den, out _, out _);
                }
                for (int k = 1; k < nz; ++k) {
                    if (Cancellation.IsCancellationRequested)
                        return Fail(PolyhedralMesherStatus.Cancelled, "operation was cancelled");
                    ExactRational planePos = InterpolateExact(rootBox.MinZ, rootBox.MaxZ, k, nz);
                    SliceCellsExact(state, null, 2, planePos.Num, planePos.Den, out _, out _);
                }
            } else if (CutMode == PolyhedralCutMode.AdaptiveOctree) {
                int div = 1 << OctreeMaxDepth;
                gridCellVol = ComputeUniformGridCellVolume(rootBox, div, div, div, state.ScaleExponent);

                var cellBoxes = new Dictionary<int, ExactBox3>();
                foreach (int cid in state.CellMaterials.Keys)
                    cellBoxes[cid] = rootBox;

                for (int depth = 0; depth < OctreeMaxDepth; ++depth) {
                    if (Cancellation.IsCancellationRequested)
                        return Fail(PolyhedralMesherStatus.Cancelled, "operation was cancelled");

                    HashSet<int> ifaceCells = FindBoundaryOrInterfaceCells(state);
                    var toRefine = new List<int>();
                    foreach (int cid in state.CellMaterials.Keys) {
                        if (depth < OctreeMinDepth || ifaceCells.Contains(cid))
                            toRefine.Add(cid);
                    }
                    if (toRefine.Count == 0) break;
                    toRefine.Sort();

                    // Group cells deterministically by their exact rational octant box.
                    var boxGroups = new Dictionary<ExactBox3, List<int>>();
                    var orderedBoxes = new List<ExactBox3>();
                    for (int i = 0; i < toRefine.Count; ++i) {
                        int cid = toRefine[i];
                        ExactBox3 b = cellBoxes[cid];
                        if (!boxGroups.TryGetValue(b, out List<int> list)) {
                            list = new List<int>();
                            boxGroups[b] = list;
                            orderedBoxes.Add(b);
                        }
                        list.Add(cid);
                    }
                    orderedBoxes.Sort();

                    for (int bi = 0; bi < orderedBoxes.Count; ++bi) {
                        if (Cancellation.IsCancellationRequested)
                            return Fail(PolyhedralMesherStatus.Cancelled, "operation was cancelled");

                        ExactBox3 b = orderedBoxes[bi];
                        ExactRational mx = ExactRational.Midpoint(b.MinX, b.MaxX);
                        ExactRational my = ExactRational.Midpoint(b.MinY, b.MaxY);
                        ExactRational mz = ExactRational.Midpoint(b.MinZ, b.MaxZ);

                        var active = new HashSet<int>(boxGroups[b]);
                        Dictionary<int, CellSplit> xSplits = SliceCellsExact(state, active, 0, mx.Num, mx.Den, out HashSet<int> xNeg, out HashSet<int> xPos);
                        UpdateChildBoxes(cellBoxes, active, xSplits, xNeg, xPos, 0, mx);

                        HashSet<int> afterX = CollectLiveChildren(active, xSplits);
                        Dictionary<int, CellSplit> ySplits = SliceCellsExact(state, afterX, 1, my.Num, my.Den, out HashSet<int> yNeg, out HashSet<int> yPos);
                        UpdateChildBoxes(cellBoxes, afterX, ySplits, yNeg, yPos, 1, my);

                        HashSet<int> afterY = CollectLiveChildren(afterX, ySplits);
                        Dictionary<int, CellSplit> zSplits = SliceCellsExact(state, afterY, 2, mz.Num, mz.Den, out HashSet<int> zNeg, out HashSet<int> zPos);
                        UpdateChildBoxes(cellBoxes, afterY, zSplits, zNeg, zPos, 2, mz);
                    }
                }
            } else if (CutMode == PolyhedralCutMode.CustomPlanes) {
                if (CustomPlanes != null) {
                    // Convert world-space rational planes into the shifted grid 2^ScaleExponent.
                    for (int pi = 0; pi < CustomPlanes.Count; ++pi) {
                        if (Cancellation.IsCancellationRequested)
                            return Fail(PolyhedralMesherStatus.Cancelled, "operation was cancelled");
                        RationalPlane rp = CustomPlanes[pi];
                        ExactRational shifted = WorldRationalToGrid(rp.Numerator, rp.Denominator, state.ScaleExponent);
                        SliceCellsExact(state, null, rp.Axis, shifted.Num, shifted.Den, out _, out _);
                    }
                }
            }

            if (MergeCoplanarFaces)
                MergeCoplanarWorkFaces(state);

            // 3. Split disconnected shells, attach inner cavities via exact ray parity, compact and build PolyhedralMesh3.
            PolyhedralMesh3 mesh = FinalizeMesh(state, out string finalizeError);
            if (mesh == null)
                return Fail(PolyhedralMesherStatus.TopologyError, finalizeError ?? "Failed to assemble closed polyhedral cells");

            PolyhedralMeshMetrics metrics = mesh.ComputeMetrics(part.ExactMaterialVolumes, gridCellVol);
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
            sw.Stop();
            metrics.WallMs = sw.Elapsed.TotalMilliseconds;
            if (!allFinite || !metrics.IsFullyConformal) {
                return Fail(PolyhedralMesherStatus.TopologyError,
                    $"Output polyhedral mesh failed verification (allFinite={allFinite}, unmatched={metrics.UnmatchedInternalFaceCount}, dangling={metrics.DanglingEdgeCount}, hanging={metrics.HangingNodeCount}, nonPlanar={metrics.ExactNonPlanarFaceCount}, nonPosVol={metrics.ZeroOrNegativeVolumeCellCount})");
            }

            Result = mesh;
            Metrics = metrics;
            Status = PolyhedralMesherStatus.Success;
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
                        error = $"CustomPlanes[{i}] has invalid Axis {rp.Axis} (must be 0, 1, or 2)";
                        return false;
                    }
                    if (rp.Denominator.Sign <= 0) {
                        error = $"CustomPlanes[{i}] must have Denominator > 0";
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

        sealed class SliceState
        {
            public int ScaleExponent;
            public List<ExactPoint3> ExactVertices = new List<ExactPoint3>();
            public Dictionary<ExactPoint3, int> VertexMap = new Dictionary<ExactPoint3, int>();
            public List<WorkFace> Faces = new List<WorkFace>();
            public Dictionary<int, int> CellMaterials = new Dictionary<int, int>();
            public int NextCellId = 1;

            public int GetOrAddVertex(ExactPoint3 p)
            {
                if (VertexMap.TryGetValue(p, out int id))
                    return id;
                id = ExactVertices.Count;
                ExactVertices.Add(p);
                VertexMap[p] = id;
                return id;
            }
        }

        // ---------------------------------------------------------------------------
        // Step 1: Exact initialization from ExactMeshPartition.Complex
        // ---------------------------------------------------------------------------

        static SliceState InitFromPartition(ExactMeshPartition part, out string error)
        {
            error = null;
            NTMesh3 complex = part.Complex;

            // Collect only vertices referenced by triangles so unused far vertices cannot shift ScaleExponent or rootBox.
            var usedVert = new bool[complex.MaxVertexID];
            foreach (int tid in complex.TriangleIndices()) {
                Index3i t = complex.GetTriangle(tid);
                if (t.a >= 0 && t.a < usedVert.Length) usedVert[t.a] = true;
                if (t.b >= 0 && t.b < usedVert.Length) usedVert[t.b] = true;
                if (t.c >= 0 && t.c < usedVert.Length) usedVert[t.c] = true;
            }

            // Find minimum binary exponent across all referenced non-zero coordinates so every input vertex becomes an integer (W = 1).
            bool anyNonZero = false;
            int minExp = int.MaxValue;
            foreach (int vid in complex.VertexIndices()) {
                if (vid < 0 || vid >= usedVert.Length || !usedVert[vid]) continue;
                Vector3d p = complex.GetVertex(vid);
                if (double.IsNaN(p.x) || double.IsInfinity(p.x) ||
                    double.IsNaN(p.y) || double.IsInfinity(p.y) ||
                    double.IsNaN(p.z) || double.IsInfinity(p.z)) {
                    error = $"Partition complex vertex {vid} has non-finite coordinate";
                    return null;
                }
                UpdateMinExp(p.x, ref minExp, ref anyNonZero);
                UpdateMinExp(p.y, ref minExp, ref anyNonZero);
                UpdateMinExp(p.z, ref minExp, ref anyNonZero);
            }
            int scaleExp = anyNonZero ? minExp : 0;

            var st = new SliceState { ScaleExponent = scaleExp };
            var vidMap = new int[complex.MaxVertexID];
            for (int i = 0; i < vidMap.Length; ++i) vidMap[i] = -1;

            foreach (int vid in complex.VertexIndices()) {
                if (vid < 0 || vid >= usedVert.Length || !usedVert[vid]) continue;
                Vector3d p = complex.GetVertex(vid);
                BigInteger ix = DoubleToGridInt(p.x, scaleExp);
                BigInteger iy = DoubleToGridInt(p.y, scaleExp);
                BigInteger iz = DoubleToGridInt(p.z, scaleExp);
                vidMap[vid] = st.GetOrAddVertex(ExactPoint3.FromInteger(ix, iy, iz));
            }

            int maxMat = 0;
            foreach (int tid in complex.TriangleIndices()) {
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
                    error = $"Partition complex triangle {tid} has duplicate vertex index";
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
                    error = $"Partition complex triangle {tid} is exactly degenerate";
                    return null;
                }
                BigInteger dist = nx * pa.X + ny * pa.Y + nz * pa.Z;
                ExactPlaneKey plane = ExactPlaneKey.Create(nx, ny, nz, dist);

                st.Faces.Add(new WorkFace {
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
            ExactRational frac = ExactRational.Create(new BigInteger(i), new BigInteger(n));
            return lo + span * frac;
        }

        static double ComputeUniformGridCellVolume(ExactBox3 rootBox, int nx, int ny, int nz, int scaleExp)
        {
            ExactRational dx = rootBox.MaxX - rootBox.MinX;
            ExactRational dy = rootBox.MaxY - rootBox.MinY;
            ExactRational dz = rootBox.MaxZ - rootBox.MinZ;
            ExactRational vol = dx * dy * dz;
            BigInteger denom = vol.Den * new BigInteger(nx) * new BigInteger(ny) * new BigInteger(nz);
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
            Dictionary<long, int> edgeCut,
            int u, int v, int axis,
            BigInteger planeNum, BigInteger planeDen)
        {
            long ek = UndirectedEdgeKey(u, v);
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
            return mid;
        }

        static Dictionary<int, CellSplit> SliceCellsExact(
            SliceState st,
            HashSet<int> targetCells,
            int axis,
            BigInteger planeNum,
            BigInteger planeDen,
            out HashSet<int> hasNeg,
            out HashSet<int> hasPos)
        {
            bool globalSlice = targetCells == null;
            var splits = new Dictionary<int, CellSplit>();
            var edgeCut = new Dictionary<long, int>();
            var multiEdgeCuts = new Dictionary<long, int[]>();

            // Step 1: Classify and split straddling polygonal faces.
            var newFaces = new List<WorkFace>(st.Faces.Count + 64);
            var faceSide = new List<sbyte>(st.Faces.Count + 64); // -1 = Neg, +1 = Pos, 0 = Coplanar, 2 = Untouched

            for (int fi = 0; fi < st.Faces.Count; ++fi) {
                WorkFace f = st.Faces[fi];
                bool touchBack = globalSlice || (f.BackCell > 0 && targetCells.Contains(f.BackCell));
                bool touchFront = globalSlice || (f.FrontCell > 0 && targetCells.Contains(f.FrontCell));
                if (!touchBack && !touchFront) {
                    newFaces.Add(f);
                    faceSide.Add(2);
                    continue;
                }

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
                    newFaces.Add(f);
                    faceSide.Add(0);
                } else if (!anyPos) {
                    newFaces.Add(f);
                    faceSide.Add(-1);
                } else if (!anyNeg) {
                    newFaces.Add(f);
                    faceSide.Add(+1);
                } else {
                    SplitStraddlingFaceExact(st, f, axis, planeNum, planeDen, edgeCut, multiEdgeCuts, newFaces, faceSide);
                }
            }

            // Step 1b: Immediately insert single-edge cut vertices into untouched neighbor faces (adaptive octree)
            // and subdivided spanning on-plane edges into any non-split neighbor faces so ZERO T-junctions exist.
            if ((!globalSlice && edgeCut.Count > 0) || multiEdgeCuts.Count > 0) {
                for (int fi = 0; fi < newFaces.Count; ++fi) {
                    if (!globalSlice && edgeCut.Count > 0 && faceSide[fi] == 2)
                        InsertCutVerticesIntoFace(newFaces[fi], edgeCut);
                    if (multiEdgeCuts.Count > 0)
                        InsertMultiCutVerticesIntoFace(newFaces[fi], multiEdgeCuts);
                }
            }

            // Step 2: Determine which target cells strictly straddle the plane (have faces on BOTH Neg and Pos).
            hasNeg = new HashSet<int>();
            hasPos = new HashSet<int>();

            for (int fi = 0; fi < newFaces.Count; ++fi) {
                sbyte s = faceSide[fi];
                if (s == 2) continue;
                WorkFace f = newFaces[fi];
                MarkCellSide(f.BackCell, s, f.Plane, true, globalSlice, targetCells, axis, hasNeg, hasPos);
                MarkCellSide(f.FrontCell, s, f.Plane, false, globalSlice, targetCells, axis, hasNeg, hasPos);
            }

            var splitCellIds = new List<int>();
            foreach (int cid in hasNeg) {
                if (hasPos.Contains(cid))
                    splitCellIds.Add(cid);
            }
            splitCellIds.Sort();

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

            if (splitCellIds.Count == 0) {
                st.Faces = newFaces;
                return splits;
            }

            // Step 3: Collect exact 2D cap boundary edges on coord[axis] = planeNum/planeDen via exact algebraic cap identity.
            var capEdgesByCell = new Dictionary<int, Dictionary<long, int>>(splitCellIds.Count);
            for (int i = 0; i < splitCellIds.Count; ++i)
                capEdgesByCell[splitCellIds[i]] = new Dictionary<long, int>();

            // Step 4: Remap BackCell and FrontCell on all faces while collecting cap edges.
            for (int fi = 0; fi < newFaces.Count; ++fi) {
                sbyte s = faceSide[fi];
                if (s == 2) continue;
                WorkFace f = newFaces[fi];
                int origBack = f.BackCell;
                int origFront = f.FrontCell;

                if (origBack > 0 && capEdgesByCell.TryGetValue(origBack, out Dictionary<long, int> backCap))
                    ContributeCapEdges(st.ExactVertices, f, false, s, axis, planeNum, planeDen, backCap);
                if (origFront > 0 && capEdgesByCell.TryGetValue(origFront, out Dictionary<long, int> frontCap))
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

                f.BackCell = newBack;
                f.FrontCell = newFront;
            }

            // Step 5: Emit exact shared polygonal cap faces (directly as polygons with optional holes, ZERO cap triangulation!).
            ExactPlaneKey posAxisPlane = CreateAxisPlane(axis, planeNum, planeDen);
            for (int i = 0; i < splitCellIds.Count; ++i) {
                int oldId = splitCellIds[i];
                CellSplit sp = splits[oldId];
                Dictionary<long, int> edgeCounts = capEdgesByCell[oldId];
                if (edgeCounts.Count == 0) continue;

                List<Polygon2D> capPolys = ExtractExact2DPolygons(st.ExactVertices, edgeCounts, posAxisPlane);
                for (int pi = 0; pi < capPolys.Count; ++pi) {
                    Polygon2D poly = capPolys[pi];
                    newFaces.Add(new WorkFace {
                        BackCell = sp.NegId,
                        FrontCell = sp.PosId,
                        OuterLoop = poly.OuterLoop,
                        HoleLoops = poly.HoleLoops,
                        Plane = posAxisPlane
                    });
                }
            }

            st.Faces = newFaces;
            return splits;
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
            HashSet<int> hasNeg, HashSet<int> hasPos)
        {
            if (cellId <= 0) return;
            if (!globalSlice && !targetCells.Contains(cellId)) return;
            if (side == -1) {
                hasNeg.Add(cellId);
            } else if (side == +1) {
                hasPos.Add(cellId);
            } else if (side == 0) {
                int nSign = plane.NormalComponent(axis).Sign;
                if (!isBack) nSign = -nSign;
                if (nSign > 0) hasNeg.Add(cellId);
                else if (nSign < 0) hasPos.Add(cellId);
            }
        }

        static void ToggleDirectedEdge(Dictionary<long, int> map, int u, int v)
        {
            if (u == v) return;
            long rev = DirectedEdgeKey(v, u);
            if (map.TryGetValue(rev, out int rc) && rc > 0) {
                if (rc == 1) map.Remove(rev);
                else map[rev] = rc - 1;
            } else {
                long fwd = DirectedEdgeKey(u, v);
                map.TryGetValue(fwd, out int fc);
                map[fwd] = fc + 1;
            }
        }

        static void ContributeCapEdges(
            List<ExactPoint3> verts,
            WorkFace f, bool reversed, sbyte side,
            int axis, BigInteger planeNum, BigInteger planeDen,
            Dictionary<long, int> capEdges)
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
                            ToggleDirectedEdge(capEdges, u, v);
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
                            ToggleDirectedEdge(capEdges, u, v);
                        }
                    }
                }
            }
        }

        static void SplitStraddlingFaceExact(
            SliceState st,
            WorkFace f,
            int axis, BigInteger planeNum, BigInteger planeDen,
            Dictionary<long, int> edgeCut,
            Dictionary<long, int[]> multiEdgeCuts,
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

            var negEdges = new Dictionary<long, int>();
            var posEdges = new Dictionary<long, int>();
            var onPlaneSet = new HashSet<int>();

            int loopCount = 1 + f.HoleLoops.Length;
            for (int li = 0; li < loopCount; ++li) {
                int[] loop = li == 0 ? f.OuterLoop : f.HoleLoops[li - 1];
                int n = loop.Length;
                for (int k = 0; k < n; ++k) {
                    int u = loop[k];
                    int v = loop[(k + 1) % n];
                    int su = CompareCoordToPlane(st.ExactVertices[u], axis, planeNum, planeDen);
                    int sv = CompareCoordToPlane(st.ExactVertices[v], axis, planeNum, planeDen);

                    if (su == 0) onPlaneSet.Add(u);
                    if (sv == 0) onPlaneSet.Add(v);

                    if (su == 0 && sv == 0) {
                        int cmp = CompareCoordsExact(st.ExactVertices[u], st.ExactVertices[v], lineAxis) * lineSign;
                        if (cmp < 0)
                            ToggleDirectedEdge(negEdges, u, v);
                        else if (cmp > 0)
                            ToggleDirectedEdge(posEdges, u, v);
                    } else if (su <= 0 && sv <= 0) {
                        ToggleDirectedEdge(negEdges, u, v);
                    } else if (su >= 0 && sv >= 0) {
                        ToggleDirectedEdge(posEdges, u, v);
                    } else {
                        int m = GetOrCreateEdgeCut(st, edgeCut, u, v, axis, planeNum, planeDen);
                        onPlaneSet.Add(m);
                        if (su < 0) {
                            ToggleDirectedEdge(negEdges, u, m);
                            ToggleDirectedEdge(posEdges, m, v);
                        } else {
                            ToggleDirectedEdge(posEdges, u, m);
                            ToggleDirectedEdge(negEdges, m, v);
                        }
                    }
                }
            }

            // Sort all on-plane vertices along +d and close negEdges / posEdges with exact opposite cut segments.
            var onPlane = new List<int>(onPlaneSet);
            onPlane.Sort((a, b) => {
                int c = CompareCoordsExact(st.ExactVertices[a], st.ExactVertices[b], lineAxis) * lineSign;
                return c != 0 ? c : a.CompareTo(b);
            });

            // Belt-and-suspenders: if any existing on-plane boundary edge spans intermediate on-plane vertices, subdivide it
            // and record the ordered subdivision so neighbor faces receive the same vertices (zero T-junctions).
            var onPlaneRank = new Dictionary<int, int>(onPlane.Count);
            for (int i = 0; i < onPlane.Count; ++i) onPlaneRank[onPlane[i]] = i;
            SubdivideSpanningOnPlaneEdges(negEdges, onPlane, onPlaneRank, multiEdgeCuts);
            SubdivideSpanningOnPlaneEdges(posEdges, onPlane, onPlaneRank, multiEdgeCuts);

            // Compute net in-degree minus out-degree at each on-plane vertex in negEdges.
            var deltaNeg = new Dictionary<int, int>(onPlane.Count);
            foreach (var kv in negEdges) {
                int u = (int)(kv.Key >> 32);
                int v = (int)(kv.Key & 0xFFFFFFFFL);
                int cnt = kv.Value;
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
                    ToggleDirectedEdge(negEdges, w0, w1);
                    ToggleDirectedEdge(posEdges, w1, w0);
                }
            }

            List<Polygon2D> negPolys = ExtractExact2DPolygons(st.ExactVertices, negEdges, f.Plane);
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

            List<Polygon2D> posPolys = ExtractExact2DPolygons(st.ExactVertices, posEdges, f.Plane);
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
            Dictionary<long, int> edges,
            List<int> onPlane,
            Dictionary<int, int> onPlaneRank,
            Dictionary<long, int[]> multiEdgeCuts)
        {
            if (onPlane.Count <= 2) return;
            List<KeyValuePair<long, int>> toSplit = null;
            foreach (var kv in edges) {
                int u = (int)(kv.Key >> 32);
                int v = (int)(kv.Key & 0xFFFFFFFFL);
                if (onPlaneRank.TryGetValue(u, out int ru) && onPlaneRank.TryGetValue(v, out int rv)) {
                    if (Math.Abs(rv - ru) > 1) {
                        if (toSplit == null) toSplit = new List<KeyValuePair<long, int>>();
                        toSplit.Add(kv);
                    }
                }
            }
            if (toSplit == null) return;
            for (int i = 0; i < toSplit.Count; ++i) {
                long key = toSplit[i].Key;
                int cnt = toSplit[i].Value;
                edges.Remove(key);
                int u = (int)(key >> 32);
                int v = (int)(key & 0xFFFFFFFFL);
                int ru = onPlaneRank[u];
                int rv = onPlaneRank[v];
                int step = rv > ru ? 1 : -1;
                for (int r = ru; r != rv; r += step) {
                    int a = onPlane[r], b = onPlane[r + step];
                    for (int c = 0; c < cnt; ++c)
                        ToggleDirectedEdge(edges, a, b);
                }

                // Store intermediate vertices ordered from min(u, v) -> max(u, v) so any neighbor face can expand cleanly.
                long ek = UndirectedEdgeKey(u, v);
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
                }
            }
        }

        static void InsertMultiCutVerticesIntoFace(WorkFace f, Dictionary<long, int[]> multiEdgeCuts)
        {
            f.OuterLoop = InsertMultiCutVerticesIntoLoop(f.OuterLoop, multiEdgeCuts);
            for (int h = 0; h < f.HoleLoops.Length; ++h)
                f.HoleLoops[h] = InsertMultiCutVerticesIntoLoop(f.HoleLoops[h], multiEdgeCuts);
        }

        static int[] InsertMultiCutVerticesIntoLoop(int[] loop, Dictionary<long, int[]> multiEdgeCuts)
        {
            int n = loop.Length;
            bool any = false;
            for (int k = 0; k < n; ++k) {
                int u = loop[k], v = loop[(k + 1) % n];
                if (multiEdgeCuts.ContainsKey(UndirectedEdgeKey(u, v))) {
                    any = true;
                    break;
                }
            }
            if (!any) return loop;

            var expanded = new List<int>(n + 4);
            for (int k = 0; k < n; ++k) {
                int u = loop[k], v = loop[(k + 1) % n];
                expanded.Add(u);
                if (multiEdgeCuts.TryGetValue(UndirectedEdgeKey(u, v), out int[] mids)) {
                    if (u < v) {
                        for (int i = 0; i < mids.Length; ++i) expanded.Add(mids[i]);
                    } else {
                        for (int i = mids.Length - 1; i >= 0; --i) expanded.Add(mids[i]);
                    }
                }
            }
            return expanded.ToArray();
        }

        static void InsertCutVerticesIntoFace(WorkFace f, Dictionary<long, int> edgeCut)
        {
            f.OuterLoop = InsertCutVerticesIntoLoop(f.OuterLoop, edgeCut);
            for (int h = 0; h < f.HoleLoops.Length; ++h)
                f.HoleLoops[h] = InsertCutVerticesIntoLoop(f.HoleLoops[h], edgeCut);
        }

        static int[] InsertCutVerticesIntoLoop(int[] loop, Dictionary<long, int> edgeCut)
        {
            int n = loop.Length;
            bool any = false;
            for (int k = 0; k < n; ++k) {
                int u = loop[k], v = loop[(k + 1) % n];
                if (edgeCut.TryGetValue(UndirectedEdgeKey(u, v), out int m) && m != u && m != v) {
                    any = true;
                    break;
                }
            }
            if (!any) return loop;

            var expanded = new List<int>(n + 2);
            for (int k = 0; k < n; ++k) {
                int u = loop[k], v = loop[(k + 1) % n];
                expanded.Add(u);
                if (edgeCut.TryGetValue(UndirectedEdgeKey(u, v), out int m) && m != u && m != v)
                    expanded.Add(m);
            }
            return expanded.ToArray();
        }

        static HashSet<int> FindBoundaryOrInterfaceCells(SliceState st)
        {
            var set = new HashSet<int>();
            for (int fi = 0; fi < st.Faces.Count; ++fi) {
                WorkFace f = st.Faces[fi];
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
            HashSet<int> active,
            Dictionary<int, CellSplit> splits,
            HashSet<int> hasNeg,
            HashSet<int> hasPos,
            int axis,
            ExactRational c)
        {
            foreach (int oldId in active) {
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

        static HashSet<int> CollectLiveChildren(HashSet<int> prev, Dictionary<int, CellSplit> splits)
        {
            var next = new HashSet<int>();
            foreach (int cid in prev) {
                if (splits.TryGetValue(cid, out CellSplit sp)) {
                    next.Add(sp.NegId);
                    next.Add(sp.PosId);
                } else {
                    next.Add(cid);
                }
            }
            return next;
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
            List<ExactPoint3> verts,
            Dictionary<long, int> edgeCounts,
            ExactPlaneKey plane)
        {
            var result = new List<Polygon2D>();
            if (edgeCounts.Count < 3) return result;

            GetProjectionAxes(plane, out int uAxis, out int vAxis, out int domSign);

            // Build deterministic sorted adjacency list of directed edges.
            var sortedEdges = new List<long>(edgeCounts.Count);
            foreach (var kv in edgeCounts) {
                for (int c = 0; c < kv.Value; ++c)
                    sortedEdges.Add(kv.Key);
            }
            sortedEdges.Sort();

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

            // Track remaining multiplicity per directed edge.
            var rem = new Dictionary<long, int>(edgeCounts);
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
            }

            if (outers.Count == 0)
                return result;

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
                    BigInteger.Multiply(BigInteger.Multiply(a.W, b.W), 2));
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
            int n = loop.Length;
            ExactPoint3 p0 = verts[loop[0]];
            BigInteger x0 = p0[uAxis], y0 = p0[vAxis], w0 = p0.W;

            ExactRational sum = ExactRational.Zero;
            for (int i = 1; i + 1 < n; ++i) {
                ExactPoint3 p1 = verts[loop[i]];
                ExactPoint3 p2 = verts[loop[i + 1]];
                BigInteger det = w0 * (p1[uAxis] * p2[vAxis] - p1[vAxis] * p2[uAxis])
                               - p1.W * (x0 * p2[vAxis] - y0 * p2[uAxis])
                               + p2.W * (x0 * p1[vAxis] - y0 * p1[uAxis]);
                if (!det.IsZero) {
                    if (domSign < 0) det = -det;
                    sum = sum + ExactRational.Create(det, w0 * p1.W * p2.W);
                }
            }
            return sum;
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

        static void MergeCoplanarWorkFaces(SliceState st)
        {
            var groups = new Dictionary<CoplanarGroupKey, List<int>>();
            var orderedKeys = new List<CoplanarGroupKey>();

            for (int fi = 0; fi < st.Faces.Count; ++fi) {
                WorkFace f = st.Faces[fi];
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

                var edgeCounts = new Dictionary<long, int>();
                for (int i = 0; i < list.Count; ++i) {
                    WorkFace f = st.Faces[list[i]];
                    int loopCount = 1 + f.HoleLoops.Length;
                    for (int li = 0; li < loopCount; ++li) {
                        int[] loop = li == 0 ? f.OuterLoop : f.HoleLoops[li - 1];
                        int n = loop.Length;
                        for (int k = 0; k < n; ++k)
                            ToggleDirectedEdge(edgeCounts, loop[k], loop[(k + 1) % n]);
                    }
                }

                List<Polygon2D> polys = ExtractExact2DPolygons(st.ExactVertices, edgeCounts, key.Plane);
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
            st.Faces = merged;
        }

        // ---------------------------------------------------------------------------
        // Step 5: Exact shell splitting, cavity nesting, compaction, and PolyhedralMesh3 build
        // ---------------------------------------------------------------------------

        static PolyhedralMesh3 FinalizeMesh(SliceState st, out string error)
        {
            error = null;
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
            var initialIds = new List<int>(st.CellMaterials.Keys);
            initialIds.Sort();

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
                int oldId = initialIds[ci];
                int matId = st.CellMaterials[oldId];
                List<int> flist = cellToFaces[oldId];
                if (flist.Count == 0) continue;

                int nf = flist.Count;
                var parent = new int[nf];
                for (int i = 0; i < nf; ++i) parent[i] = i;

                // Union faces of this cell that share an undirected edge.
                var edgeFirst = new Dictionary<long, int>();
                for (int i = 0; i < nf; ++i) {
                    WorkFace f = st.Faces[flist[i]];
                    int loopCount = 1 + f.HoleLoops.Length;
                    for (int li = 0; li < loopCount; ++li) {
                        int[] loop = li == 0 ? f.OuterLoop : f.HoleLoops[li - 1];
                        int n = loop.Length;
                        for (int k = 0; k < n; ++k) {
                            long ek = UndirectedEdgeKey(loop[k], loop[(k + 1) % n]);
                            if (edgeFirst.TryGetValue(ek, out int prev))
                                UfUnion(parent, prev, i);
                            else
                                edgeFirst[ek] = i;
                        }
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
                            error = $"Zero-volume shell encountered in cell {oldId}";
                            return null;
                        }
                    }

                    var posCellIds = new int[posShells.Count];
                    for (int pi = 0; pi < posShells.Count; ++pi) {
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
                            error = $"Negative cavity shell in cell {oldId} is not enclosed by any positive shell";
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
                    error = $"Face {fi} has no assigned owner or neighbor cell";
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
            var polyCells = new PolyhedralCell[totalCells];
            for (int ci = 0; ci < totalCells; ++ci) {
                int[] fids = cellFaceIdsList[ci].ToArray();
                bool[] frev = cellFaceRevList[ci].ToArray();
                int shellCount = finalCellShellCounts[ci];

                ExactRational vol6 = ComputeCellExactVol6(compactExact, polyFaces, fids, frev);
                double vol = vol6.Sign == 0 ? 0.0 : ExactPoint3.ToDouble(vol6.Num, vol6.Den * 6, 3 * st.ScaleExponent);
                double area = ComputeCellSurfaceArea(worldVerts, polyFaces, fids);

                Vector3d centroid = ComputeCellVertexStats(compactExact, worldVerts, polyFaces, fids,
                    out int distinctVertCount, out bool anyHole, out bool allQuadsNoCollinear);

                bool isConvex = shellCount == 1 && !anyHole && CheckCellConvexExact(compactExact, polyFaces, fids, frev);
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
            ExactRational sum = ExactRational.Zero;
            int loopCount = 1 + holeLoops.Length;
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
                        sum = sum + ExactRational.Create(det, p0.W * pa.W * pb.W);
                }
            }
            return sum;
        }

        static ExactRational ComputeShellExactVol6(
            List<ExactPoint3> verts, List<WorkFace> faces, List<int> flist, List<int> localIndices, int cellId)
        {
            ExactRational sum = ExactRational.Zero;
            for (int i = 0; i < localIndices.Count; ++i) {
                WorkFace f = faces[flist[localIndices[i]]];
                bool rev = f.BackCell != cellId;
                sum = sum + ComputeFaceVol6Term(verts, f.OuterLoop, f.HoleLoops, rev);
            }
            return sum;
        }

        static ExactRational ComputeCellExactVol6(
            List<ExactPoint3> verts, PolyhedralFace[] faces, int[] fids, bool[] frev)
        {
            ExactRational sum = ExactRational.Zero;
            for (int i = 0; i < fids.Length; ++i) {
                PolyhedralFace f = faces[fids[i]];
                sum = sum + ComputeFaceVol6Term(verts, f.OuterLoop, f.HoleLoops, frev[i]);
            }
            return sum;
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
                        double m = Math.Max(Math.Abs(d.x), Math.Max(Math.Abs(d.y), Math.Abs(d.z)));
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

        static bool CheckCellConvexExact(
            List<ExactPoint3> exactVerts, PolyhedralFace[] faces, int[] fids, bool[] frev)
        {
            var vertSet = new HashSet<int>();
            for (int i = 0; i < fids.Length; ++i) {
                int[] loop = faces[fids[i]].OuterLoop;
                for (int k = 0; k < loop.Length; ++k)
                    vertSet.Add(loop[k]);
            }

            for (int i = 0; i < fids.Length; ++i) {
                ExactPlaneKey plane = frev[i] ? faces[fids[i]].ExactPlane.Flipped() : faces[fids[i]].ExactPlane;
                foreach (int vid in vertSet) {
                    if (plane.SignedEval(exactVerts[vid]).Sign > 0)
                        return false;
                }
            }
            return true;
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
