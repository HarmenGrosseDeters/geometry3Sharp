// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Diagnostics;
using g3;

namespace gs
{
    /// <summary>
    /// Rebuilds a (possibly broken) mesh as a closed solid: samples the fast mesh winding number of the
    /// input on a grid and extracts the WindingIso surface, which is closed, has no self-intersections
    /// and no interior parts. Holes in the input are spanned by the iso-surface.
    ///
    /// Methods:
    ///   - DualContouring: edge crossings are projected onto the input mesh and its triangle normals are
    ///     used as Hermite data, so flat faces and sharp edges of the input are reproduced. Far fewer
    ///     triangles than marching cubes. Can produce a few non-manifold spots, which the cleanup pass
    ///     and the result checks handle.
    ///   - MarchingCubes: robust, but rounds sharp edges and produces many triangles.
    ///
    /// Features smaller than CellSize are lost in both cases.
    ///
    /// Behaviour: the input mesh is not modified (an oriented copy is used, with inside-out parts flipped so
    /// inverted inputs still give their solid; WindingContouring.OrientedCopy reads the nesting of closed shells by the nonzero rule, #2609: the solid is where the winding number
    /// is not 0, so an outward shell inside another, eg an insert in a housing, merges and an inward shell inside an outward one is a cavity;
    /// ComponentsFlippedByNesting counts the shells that the parity reading would reverse differently and MinVolumeIoU refuses an input where the two readings differ by more than half).
    /// Compute() writes a new mesh to Result; the input triangulation
    /// and attributes are not kept. Cost grows with the resolution: a full grid for Adaptive = false, about
    /// the surface area in cells for Adaptive = true (much cheaper at fine resolutions).
    ///
    /// Use this to rebuild any input (soups, open, self-intersecting) as a solid; prefer MeshAutoRepair to
    /// keep the input triangles, MeshRobustRepair to try that first and solidify only if needed, and
    /// ExactMeshBoolean.Resolve for an exact (not remeshed) resolution of self-intersections of closed meshes.
    /// </summary>
    public class MeshWindingNumberSolidify
    {
        /// <summary> input mesh (not modified) </summary>
        public DMesh3 Mesh;

        /// <summary> iso-surface extraction method, see class comment </summary>
        public enum Methods { DualContouring = 0, MarchingCubes = 1 }
        /// <summary> iso-surface extraction method; default DualContouring </summary>
        public Methods Method = Methods.DualContouring;

        /// <summary> grid cell size. If zero or negative, uses bounding box diagonal / GridResolution; NaN or infinite: Compute fails </summary>
        public double CellSize = 0;
        /// <summary> number of cells along the bounding box diagonal, used if CellSize is zero </summary>
        public int GridResolution = 128;

        /// <summary>
        /// The input's solid is its oriented copy (WindingContouring.OrientedCopy), which reads the nesting of closed shells by the nonzero rule. If the parity reading differs
        /// (ComponentsFlippedByNesting above 0) in volume from it by more than 1 - MinVolumeIoU (and more than half: the bound is min(MinVolumeIoU, 0.5)) and an
        /// outward shell lies inside an outward one, Compute() is false with ResultReason NestingAmbiguous (an insert in a housing, or a cavity modelled with the wrong orientation: the result
        /// would be hollow where the union is solid); below that difference it only reports the count. 0 or less: no refusal (the count is still
        /// reported). Default 0.99, as MeshRobustRepair.MinVolumeIoU. An input without an outward shell inside an outward one is not affected (an inward shell inside an inward one merges and
        /// is never refused). Above 1 every input with such a shell is refused (no two readings have an IoU above 1); NaN is taken as "0 or less": no refusal
        /// </summary>
        public double MinVolumeIoU = 0.99;

        /// <summary> (internal callers that judge the nesting themselves, MeshRobustRepair) false: no nesting check at all (no count, no refusal) </summary>
        internal bool NestingCheck = true;

        /// <summary>
        /// (internal callers that do not read HiddenGapEdges / HiddenWallEdges / GapEdgesPerLevel, eg MeshRobustRepair)
        /// true: skip the final-level hidden gap/wall edge check once MaxRefineLevels has been reached; output mesh is bit-identical
        /// </summary>
        internal bool SkipFinalGapCheck = false;

        /// <summary>
        /// the number of closed components of the input that the oriented copy reverses although they are outward by their own volume (#1609, see
        /// MinVolumeIoU and MeshRobustRepair.ComponentsFlippedByNesting) in the last Compute(): 0 for an input without a shell inside another, and for a real cavity
        /// </summary>
        public int ComponentsFlippedByNesting { get; private set; }

        /// <summary>
        /// ResultReason of a Compute() that is false because the input has outward shells inside others (ComponentsFlippedByNesting above 0) that the
        /// oriented copy takes for cavities, and its solid differs from the plain union of the input's shells by more than 1 - MinVolumeIoU
        /// </summary>
        public const string NestingAmbiguous = "nesting ambiguous: an outward inner shell fills more than half of the shell around it";

        /// <summary>
        /// ResultReason of a Compute() that is false because the input is a closed mesh with a volume (its enclosed volume is above 1e-9 of the volume of its bounding box)
        /// but the result is empty. Either the input is thinner than CellSize (a foil, a thin wall) and was lost: use a smaller CellSize / a larger GridResolution. Or its parts cancel each other
        /// (a body stored a second time, inside out): no cell size helps, remove the copy or turn it
        /// </summary>
        public const string EmptyResult = "result empty: input thinner than the cell size, or its parts cancel each other";

        /// <summary> ResultReason when the result self-intersects at the cell size and at half of it: a wall thinner than about a cell; Result is null </summary>
        public const string SelfIntersectingResult = "result self-intersects: walls thinner than the cell size";

        /// <summary>
        /// "", NestingAmbiguous, EmptyResult, SelfIntersectingResult or "cancelled" (CancelF ended Compute() or FinishPostProcess()) after the last Compute(): the reason of a refusal because of the nesting of the input, of an empty result of an input with volume, or of a result that self-intersects at the cell and at half of it; the other failures (see Compute()) leave it empty
        /// </summary>
        public string ResultReason { get; private set; } = "";

        /// <summary> winding number iso-value of the surface: points with a winding number above it are inside </summary>
        public double WindingIso = 0.5;

        /// <summary>
        /// Use an adaptive octree (WindingNumberOctree) to evaluate the winding number only near the
        /// surface instead of a full grid. Same result, much less work at fine resolutions.
        /// Dual contouring only (ignored for marching cubes).
        /// </summary>
        public bool Adaptive = false;

        /// <summary> accuracy of the fast winding number (DMeshAABBTree3.FWNBeta); larger is more exact and slower </summary>
        public double FastWindingBeta = 1.5;

        /// <summary>
        /// If true, evaluate the exact ray-plus-boundary winding number (DMeshAABBTree3.WindingNumber and exact +x
        /// row-ray MeshWindingNumberGrid) instead of FastWindingNumber. Faster and exact (zero dipole error) on
        /// closed meshes (including unwelded closed soups) and open meshes with small boundaries; FastWindingNumber
        /// remains faster on disconnected triangle soups.
        /// </summary>
        public bool UseExactWinding = false;


        /// <summary>
        /// If the result has hidden gaps or walls (gaps or material narrower than a cell, see
        /// DualContouring.HiddenGapF / HiddenWallF), the cell size is halved until the narrowest is about two
        /// cells wide (see WindingContouring.ContourRefined); at most this many halvings. Hidden gaps make the
        /// surfaces on both sides intersect, thin walls vanish or break up. With LocalRefinement only the
        /// cells around them are refined; otherwise each level roughly quadruples the work (the octree work
        /// scales with the surface). Adaptive (octree) mode only.
        /// </summary>
        public int MaxRefineLevels = 2;
        /// <summary>
        /// refine only for at least this many hidden gap / wall edges (fewer are reported in HiddenGapEdges /
        /// HiddenWallEdges)
        /// </summary>
        public int MinRefineEdges = 8;
        /// <summary>
        /// refine only the cells around hidden gaps / walls (the rest keeps the cell size, see
        /// WindingContouring.ContourRefined); false: refine the whole grid
        /// </summary>
        public bool LocalRefinement = true;

        /// <summary> max number of input surfaces considered along one grid edge </summary>
        public int MaxEdgeHits = 8;

        /// <summary> run MeshPostRepairCleanup on the result (removes marching cubes slivers etc) </summary>
        public bool CleanupResult = true;

        /// <summary>
        /// If > 0, simplify the result with a quadric-error Reducer, collapsing edges as long as the error
        /// stays below about (ReduceTolerance * CellSize) distance. Flat regions collapse to few triangles.
        /// </summary>
        public double ReduceTolerance = 0.05;

        /// <summary>
        /// If true, the contour is checked for self-intersections before the cleanup and the reduction; if it
        /// has any, those are skipped (they rarely remove self-intersections and are a large part of the cost):
        /// Compute() then returns true with the raw contour in Result and StoppedOnSelfIntersections set;
        /// FinishPostProcess() completes it. For callers that discard self-intersecting results anyway
        /// (MeshRobustRepair). The check is free where the dual contouring already verified its result.
        /// </summary>
        public bool StopIfSelfIntersecting = false;

        /// <summary>
        /// If true (default), a contour that is not known to be free of self-intersections (the plain grid path, an adaptive contour that
        /// its own check did not clear) is checked exactly; a self-intersecting one (walls thinner than about a cell) is computed again at half
        /// the cell (8 times the nodes, within the grid limits) once, and if that one self-intersects too, or does not fit, Compute() returns
        /// false with ResultReason SelfIntersectingResult and no Result. If the grid was padded in front of an opening and the one at
        /// half the cell would have more than 64 million nodes (several GB), there is no second run. False: the contour is not checked (the earlier behaviour, bit for bit).
        /// With coordinates beyond a million cells, corners of crossing triangles are first moved by at most 1/1000 of the cell, up to
        /// three times, before a result is refused; if that leaves no crossing, the result is returned.
        /// Not with StopIfSelfIntersecting, whose caller handles the intersections.
        /// </summary>
        public bool RetryOnSelfIntersections = true;
        /// <summary> true if the last Compute() ran again at half the cell because the contour self-intersected (UsedCellSize is then that half) </summary>
        public bool RetriedOnSelfIntersections;
        double retryCell = 0;
        int retryDepth = 0;
        /// <summary> (tests) replaces the exact check of the result: gets the result and the attempt (0 first, 1 at half the cell), returns whether it intersects; the real scenes that do are platform dependent at the margin </summary>
        [ThreadStatic] internal static Func<DMesh3, int, bool> SelfIntersectionVerdictForTests;
        /// <summary> (tests) a grid node limit of the plain path in place of DualContouring.MaxGridNodes (a static that other tests share); 0: none </summary>
        [ThreadStatic] internal static long GridNodeLimitForTests;
        // above this many nodes a padded grid is not computed a second time at half the cell (about 33 bytes per node, over 2 GB)
        const long MaxPaddedRetryNodes = 64000000;
        /// <summary> (tests) in place of MaxPaddedRetryNodes; 0: none </summary>
        [ThreadStatic] internal static long PaddedRetryNodeLimitForTests;
        // the nodes of the grid of the last compute_grid if it was padded, else 0
        long paddedNodes;

        /// <summary> return true to cancel; Compute() then returns false and Result is null (also when the cancel is first seen after the post-processing; FinishPostProcess() leaves Result null then). It is polled until it returns true once, and that is remembered for the Compute(); null counts as never cancelled </summary>
        public Func<bool> CancelF = () => { return false; };

        // CancelF read through a latch: true from the first time it was true until the next Compute() / FinishPostProcess() (a CancelF that is true
        // once is consumed by whoever polls it first, eg the post-processing, which then skips the rest; null counts as never cancelled)
        bool cancelSeen;
        bool Cancelled()
        {
            if (cancelSeen == false && CancelF != null && CancelF())
                cancelSeen = true;
            return cancelSeen;
        }

        /// <summary>
        /// Compute the topology certificate of the contour (docs/internal/design/CONTOURING_TOPOLOGY.md): for a clean input (closed,
        /// manifold, consistently oriented, no self-intersections and no triangle of zero area, after merging vertices with
        /// identical coordinates) and the adaptive dual contouring (Adaptive, Methods.DualContouring), exact tests per grid
        /// cell that the level set of the input's winding number (its components across which the winding number steps
        /// from 0 to 1) and the contour cross the cell in the same way. TopologyCertified and UncertifiedCells report the
        /// result. Off by default; it does not change the contour or the result. The reference is the input as given: an
        /// inside-out part (winding number -1 inside) is not on the level set, although the contouring makes it solid, so an
        /// input with inside-out parts (or wholly inside out) is not certified where they are.
        /// </summary>
        public bool ComputeTopologyCertificate = false;
        /// <summary> (tests) the certificate's cell tests in parallel (the same result as serial, bit for bit) </summary>
        internal bool CertificateParallel = true;
        /// <summary> (tests) the certificate's block test (Theorem 6 of the design note; on by default) </summary>
        internal bool CertificateBlocks = true;
        /// <summary> (tests, benchmark) the blocks the certificate of the last Compute() tried, certified, and their cells </summary>
        internal int CertificateBlocksTried, CertificateBlocksCertified, CertificateBlockCells;
        internal int[] CertificateBlockLeft = new int[5];
        internal int CertificateBlocksGrown, CertificateGrownCells, CertificateClustersTakenIn, CertificateBlocksTakenIn;
        internal int CertificateGrowRounds = 2;
        /// <summary> (tests) the fewest cells per chunk of the certificate's parallel path </summary>
        internal int CertificateMinChunk = 2048;

        // outputs
        /// <summary> the solid surface computed by Compute() (a new, compacted mesh); null before </summary>
        public DMesh3 Result;
        /// <summary> dual contouring: number of triangles left out of the contour for non-manifold edges (0 for marching cubes) </summary>
        public int NonManifoldTriangles;
        /// <summary> adaptive dual contouring: refinements around polygons left out for non-manifold edges </summary>
        public int NonManifoldRefinements;
        /// <summary> number of winding number evaluations: a counter of work that can differ by a few between runs; Result does not </summary>
        public int WindingEvaluations;
        /// <summary>
        /// (internal: MeshRobustRepair's counted work) the winding number octree nodes of the adaptive contour (independent of the thread schedule,
        /// unlike WindingEvaluations); 0 for the grid (Adaptive off)
        /// </summary>
        internal long WindingNodes;
        /// <summary> hidden gap edges in the final result (0 = none), and the cell size it was computed with </summary>
        public int HiddenGapEdges;
        /// <summary> grid edges through material thinner than a cell in the final result (0 = none) </summary>
        public int HiddenWallEdges;
        /// <summary> hidden gap edges at each refinement level </summary>
        public List<int> GapEdgesPerLevel = new List<int>();
        /// <summary> finest cell size used (CellSize unless refined) </summary>
        public double UsedCellSize;
        /// <summary> local refinement: number of cells (of CellSize) refined, and the refinement factor (CellSize / UsedCellSize) </summary>
        public int RefinedCells, RefineFactor = 1;
        /// <summary>
        /// true if Compute() stopped before the post-processing because the contour self-intersects (see
        /// StopIfSelfIntersecting); Result is then the raw contour
        /// </summary>
        public bool StoppedOnSelfIntersections;
        /// <summary>
        /// true if the topology certificate (ComputeTopologyCertificate) proves that Result is ambient isotopic to the level
        /// set of the input's winding number (Theorem 1 of docs/internal/design/CONTOURING_TOPOLOGY.md): the contour is certified
        /// and Result is the contour itself (CleanupResult false and ReduceTolerance 0: the cleanup and the reduction are
        /// not covered by the proof). False if not computed.
        /// </summary>
        public bool TopologyCertified;
        /// <summary>
        /// true if the topology certificate proves that the contour (before the cleanup and the reduction) is ambient
        /// isotopic to the level set of the input's winding number; false if not computed
        /// </summary>
        public bool ContourTopologyCertified;
        /// <summary> the outcome of the topology certificate of the last Compute() (NotComputed if ComputeTopologyCertificate is off) </summary>
        public ContouringCertificateStatus TopologyCertificateStatus = ContouringCertificateStatus.NotComputed;
        /// <summary>
        /// the grid cells of the contour that the topology certificate does not certify, with a reason each (empty if it
        /// certifies the contour or was not computed). With uncertified cells: inside the union of the certified cells, the
        /// contour differs from the level set only by a deformation that keeps every grid cell, face and edge in place
        /// (Theorem 1b); nothing is claimed inside the uncertified cells, and so nothing about the topology of the whole (a
        /// handle can hide in one uncertified cell). Cells that fail the per-cell test can still be certified as part of a
        /// block (Theorem 6, section 7.10: a cluster of them that is a ball, in which the level set and the contour are both
        /// disjoint disks); they are not listed here, and the deformation keeps such a block in place as a whole.
        /// </summary>
        public List<ContouringUncertifiedCell> UncertifiedCells = new List<ContouringUncertifiedCell>();

        /// <summary>
        /// milliseconds per phase of the last Compute(), eg "winding", "contour", "selfint" (the check for
        /// StopIfSelfIntersecting), "cleanup", "reduce"; "nesting" only if the check found an outward shell inside another shell
        /// </summary>
        public Dictionary<string, long> PhaseMilliseconds = new Dictionary<string, long>();

        Stopwatch phase_timer = new Stopwatch();
        void end_phase(string name)
        {
            PhaseMilliseconds[name] = phase_timer.ElapsedMilliseconds;
            phase_timer.Restart();
        }

        public MeshWindingNumberSolidify(DMesh3 mesh)
        {
            Mesh = mesh;
        }

        /// <summary>
        /// Compute the solid surface into Result.
        /// </summary>
        /// <returns>
        /// false if the input is empty, CellSize is NaN or infinite, the cell size is not positive, the grid (or
        /// octree depth) would be too large for the cell size, the nesting of the input is ambiguous (MinVolumeIoU, ResultReason
        /// NestingAmbiguous), the result self-intersects at the cell and at half of it, also after the small move far from the origin (see RetryOnSelfIntersections; SelfIntersectingResult), or the computation was cancelled, with Result null
        /// (also after an earlier success); true otherwise.
        /// </returns>
        public bool Compute()
        {
            bool ok = compute_framed();
            if (ok == false && cancelSeen)
                ResultReason = "cancelled";
            return ok;
        }

        bool compute_framed()
        {
            // always on a copy scaled by a power of two to an extent in [1, 2) (exact; an extent that is already in [1, 2) is used as it
            // is): the grid takes a float cell size (infinite above 3e38, 0 below 1e-45), the squares of lengths overflow, and the
            // absolute tolerances and float intermediates of the spatial queries and the octree make the result differ between
            // scales within [2^-100, 2^100] too (below an extent of about 2^-25, and at coordinates of 2^72 to 2^98: F4 of
            // RepairCampaignFindings). A 2^k scale then gives the unit-scale result times 2^k (QA 2.0 T1 finding R32, F4). The
            // exception is a mesh that cannot be scaled exactly (a tiny extent far from the origin, subnormal coordinates): it runs as it is
            cancelSeen = false;      // (a cancel of an earlier Compute() must not stay: the scaled-copy branch below polls this instance's latch from the inner one, which resets only its own)
            double s = MeshRepairMetrics.unit_scale_for_mesh(Mesh, true, 0, 0);
            finishScale = 1;
            if (s == 1 || Mesh.TriangleCount == 0 || MathUtil.IsFinite(CellSize) == false)
                return compute_unit();
            finishScale = s;
            DMesh3 copy = new DMesh3(Mesh);
            MeshRepairMetrics.ScaleVertices(copy, s);
            var inner = new MeshWindingNumberSolidify(copy) {
                Method = Method, CellSize = CellSize * s, GridResolution = GridResolution, WindingIso = WindingIso,
                Adaptive = Adaptive, FastWindingBeta = FastWindingBeta, UseExactWinding = UseExactWinding,
                MaxRefineLevels = MaxRefineLevels, MinRefineEdges = MinRefineEdges, LocalRefinement = LocalRefinement,
                MaxEdgeHits = MaxEdgeHits, CleanupResult = CleanupResult, ReduceTolerance = ReduceTolerance,
                StopIfSelfIntersecting = StopIfSelfIntersecting, RetryOnSelfIntersections = RetryOnSelfIntersections, CancelF = Cancelled, KeepRawContour = KeepRawContour,
                ComputeTopologyCertificate = ComputeTopologyCertificate, CertificateParallel = CertificateParallel,
                CertificateMinChunk = CertificateMinChunk, CertificateBlocks = CertificateBlocks,
                CertificateGrowRounds = CertificateGrowRounds, MinVolumeIoU = MinVolumeIoU, NestingCheck = NestingCheck,
                SkipFinalGapCheck = SkipFinalGapCheck
            };
            bool ok = inner.compute_unit();
            ComponentsFlippedByNesting = inner.ComponentsFlippedByNesting;
            ResultReason = inner.ResultReason;
            CertificateBlocksTried = inner.CertificateBlocksTried; CertificateBlocksCertified = inner.CertificateBlocksCertified;
            CertificateBlockCells = inner.CertificateBlockCells; CertificateBlockLeft = inner.CertificateBlockLeft;
            CertificateBlocksGrown = inner.CertificateBlocksGrown; CertificateGrownCells = inner.CertificateGrownCells;
            CertificateClustersTakenIn = inner.CertificateClustersTakenIn; CertificateBlocksTakenIn = inner.CertificateBlocksTakenIn;
            Result = inner.Result;
            if (Result != null)
                MeshRepairMetrics.ScaleVertices(Result, 1 / s);
            RawContour = inner.RawContour;
            if (RawContour != null)
                MeshRepairMetrics.ScaleVertices(RawContour, 1 / s);
            gridFillIntersections = inner.gridFillIntersections;
            NonManifoldTriangles = inner.NonManifoldTriangles; NonManifoldRefinements = inner.NonManifoldRefinements;
            WindingEvaluations = inner.WindingEvaluations; WindingNodes = inner.WindingNodes; HiddenGapEdges = inner.HiddenGapEdges; HiddenWallEdges = inner.HiddenWallEdges;
            GapEdgesPerLevel = inner.GapEdgesPerLevel; UsedCellSize = inner.UsedCellSize / s;
            RefinedCells = inner.RefinedCells; RefineFactor = inner.RefineFactor;
            StoppedOnSelfIntersections = inner.StoppedOnSelfIntersections; RetriedOnSelfIntersections = inner.RetriedOnSelfIntersections;
            PhaseMilliseconds = inner.PhaseMilliseconds;
            TopologyCertified = inner.TopologyCertified; ContourTopologyCertified = inner.ContourTopologyCertified;
            TopologyCertificateStatus = inner.TopologyCertificateStatus;
            // (the cells in the input's frame: a power of two, exact)
            UncertifiedCells = new List<ContouringUncertifiedCell>(inner.UncertifiedCells.Count);
            foreach (ContouringUncertifiedCell c in inner.UncertifiedCells)
                UncertifiedCells.Add(new ContouringUncertifiedCell() { Box = new AxisAlignedBox3d(c.Box.Min / s, c.Box.Max / s), Reason = c.Reason });
            return ok;
        }

        // a closed mesh with |signed volume| (about the centre of the bounds) above 1e-9 of the volume of the bounds (an open sheet has
        // no solid: an empty result is right for it)
        static bool has_volume(DMesh3 mesh, AxisAlignedBox3d bounds)
        {
            if (mesh.IsClosed() == false)
                return false;
            Vector3d c = bounds.Center;
            double sum = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, d = Vector3d.Zero;
                mesh.GetTriVertices(tid, ref a, ref b, ref d);
                sum += (a - c).Dot((b - c).Cross(d - c));
            }
            double boxVolume = bounds.Width * bounds.Height * bounds.Depth;
            if (Math.Abs(sum) / 6 > 1e-9 * boxVolume)
                return true;
            // (parts that face different ways cancel each other)
            var parts = new MeshConnectedComponents(mesh);
            parts.FindConnectedT();
            if (parts.Count < 2)
                return false;
            sum = 0;
            foreach (MeshConnectedComponents.Component part in parts)
                sum += Math.Abs(MeshMeasurements.VolumeArea(mesh, part.Indices, vid => mesh.GetVertex(vid) - c).x);
            return sum > 1e-9 * boxVolume;
        }

        bool compute_unit()
        {
            cancelSeen = false;
            gridFillIntersections = 0;
            paddedNodes = 0;
            RawContour = null;
            StoppedOnSelfIntersections = false;
            Result = null;      // set only on success, below
            UsedCellSize = 0;
            NonManifoldTriangles = 0;
            NonManifoldRefinements = 0;
            WindingEvaluations = 0;
            WindingNodes = 0;
            HiddenGapEdges = 0;
            HiddenWallEdges = 0;
            GapEdgesPerLevel = new List<int>();
            RefinedCells = 0;
            RefineFactor = 1;
            PhaseMilliseconds.Clear();
            TopologyCertified = ContourTopologyCertified = false;
            CertificateBlocksTried = CertificateBlocksCertified = CertificateBlockCells = 0;
            CertificateBlocksGrown = CertificateGrownCells = CertificateClustersTakenIn = CertificateBlocksTakenIn = 0; CertificateBlockLeft = new int[5];
            TopologyCertificateStatus = ComputeTopologyCertificate && !(Adaptive && Method == Methods.DualContouring) ? ContouringCertificateStatus.NotSupported : ContouringCertificateStatus.NotComputed;
            UncertifiedCells = new List<ContouringUncertifiedCell>();
            ComponentsFlippedByNesting = 0;
            ResultReason = "";
            if (retryDepth == 0) RetriedOnSelfIntersections = false;
            // (checked here: a NaN would pass as "automatic" below, +infinity as a valid size)
            if (MathUtil.IsFinite(CellSize) == false)
                return false;
            // bounds of the triangles: CachedBounds includes unused vertices, which can lie far away
            AxisAlignedBox3d bounds = MeshRepairMetrics.TriangleBounds(Mesh);
            double cellSize = retryCell > 0 ? retryCell : (CellSize > 0) ? CellSize : bounds.DiagonalLength / GridResolution;
            if (!(cellSize > 0) || MathUtil.IsFinite(cellSize) == false || Mesh.TriangleCount == 0)
                return false;
            if (Adaptive && Method == Methods.DualContouring) {
                if (WindingNumberOctree.RequiredDepth(bounds, cellSize) > WindingNumberOctree.MaxSupportedDepth)
                    return false;
            } else {
                Vector3d n = bounds.Diagonal / cellSize + 16 * Vector3d.One;
                if (!(n.x * n.y * n.z <= (GridNodeLimitForTests > 0 ? GridNodeLimitForTests : DualContouring.MaxGridNodes)))
                    return false;
            }

            // (#1609) outward shells inside others: the oriented copy takes them for cavities
            if (NestingCheck && Mesh.TriangleCount > 0) {
                phase_timer.Restart();
                int nested;
                bool ambiguous = MeshRepairMetrics.NestingAmbiguous(Mesh, MinVolumeIoU, out nested, Cancelled);
                ComponentsFlippedByNesting = nested;
                if (nested > 0)
                    end_phase("nesting");
                if (Cancelled())
                    return false;
                if (ambiguous) {
                    ResultReason = NestingAmbiguous;
                    return false;
                }
            }
            phase_timer.Restart();
            double baseCell = cellSize;      // (ContourRefined moves cellSize to the finest cell: the retry halves this one)
            bool knownFree = false;
            DMesh3 contour;
            if (Adaptive && Method == Methods.DualContouring) {
                WindingContouring wc = new WindingContouring(new DMesh3[] { Mesh }, null, FastWindingBeta, UseExactWinding) {
                    Iso = WindingIso, MaxEdgeHits = MaxEdgeHits, CancelF = Cancelled, LocalRefinement = LocalRefinement,
                    SkipFinalGapCheck = SkipFinalGapCheck,
                    ComputeTopologyCertificate = ComputeTopologyCertificate, CertificateParallel = CertificateParallel,
                    CertificateMinChunk = CertificateMinChunk, CertificateBlocks = CertificateBlocks, CertificateGrowRounds = CertificateGrowRounds
                };
                contour = wc.ContourRefined(ref cellSize, MaxRefineLevels, MinRefineEdges);
                CertificateBlocksTried = wc.CertificateBlocksTried; CertificateBlocksCertified = wc.CertificateBlocksCertified;
                CertificateBlockCells = wc.CertificateBlockCells; CertificateBlockLeft = wc.CertificateBlockLeft;
                CertificateBlocksGrown = wc.CertificateBlocksGrown; CertificateGrownCells = wc.CertificateGrownCells;
                CertificateClustersTakenIn = wc.CertificateClustersTakenIn; CertificateBlocksTakenIn = wc.CertificateBlocksTakenIn;
                WindingEvaluations = wc.WindingEvaluations;
                WindingNodes = wc.WindingNodes;
                NonManifoldTriangles = wc.NonManifoldTriangles;
                NonManifoldRefinements = wc.NonManifoldRefinements;
                HiddenGapEdges = wc.HiddenGapEdges;
                HiddenWallEdges = wc.HiddenWallEdges;
                GapEdgesPerLevel = new List<int>(wc.GapEdgesPerLevel);
                RefinedCells = wc.RefinedCells; RefineFactor = wc.RefineFactor;
                knownFree = wc.SelfIntersectionFree;
                if (ComputeTopologyCertificate) {
                    TopologyCertificateStatus = wc.CertificateStatus;
                    UncertifiedCells = wc.UncertifiedCells;
                    ContourTopologyCertified = wc.CertificateStatus == ContouringCertificateStatus.Certified;
                }
                foreach (var kv in wc.PhaseMilliseconds) PhaseMilliseconds["contour." + kv.Key] = kv.Value;
                end_phase("contour");
            } else {
                gridFillIntersections = 0;
                contour = compute_grid(cellSize);
            }
            UsedCellSize = cellSize;
            if (Cancelled() || contour == null)
                return false;

            RawContour = KeepRawContour ? new DMesh3(contour) : null;
            if (StopIfSelfIntersecting && knownFree == false) {
                // (intersections the hole fill added are known: the check would find them, and they stay in the frame shift of the grid path)
                bool intersects = gridFillIntersections > 0 || MeshRepairMetrics.HasSelfIntersections(contour);
                end_phase("selfint");
                if (intersects) {
                    Result = contour;
                    StoppedOnSelfIntersections = true;
                    TopologyCertified = ContourTopologyCertified;
                    return true;
                }
            }
            DMesh3 processed = WindingContouring.PostProcess(contour, CleanupResult, ReduceTolerance, cellSize, Cancelled, end_phase, knownFree);
            // a cancel first seen during the post-processing skipped (part of) it: the mesh is not the result, and the reason is not
            // an empty result. Result is set after this last poll, so a CancelF that throws there leaves no result either
            if (Cancelled())
                return false;
            bool parted = false;
            if (RetryOnSelfIntersections && StopIfSelfIntersecting == false && (knownFree == false || CleanupResult)) {      // (a contour that is free can get intersections from the cleanup: 38498, #2665)
                bool intersects = processed != null && (SelfIntersectionVerdictForTests != null ? SelfIntersectionVerdictForTests(processed, retryDepth) : MeshRepairMetrics.HasSelfIntersections(processed));
                end_phase("selfint");
                if (intersects) {
                    // (8 times the nodes: a padded grid can be too large for it; not found to help there either)
                    long retryLimit = PaddedRetryNodeLimitForTests > 0 ? PaddedRetryNodeLimitForTests : MaxPaddedRetryNodes;
                    if (retryDepth > 0 || 8 * paddedNodes > retryLimit) {
                        // the last chance before a refusal
                        parted = part_touching_sheets(processed, cellSize);
                        if (parted == false) {
                            ResultReason = SelfIntersectingResult;
                            return false;
                        }
                    } else {
                        // once more at half the cell; the nested call refuses if that one self-intersects too or does not fit
                        retryDepth = 1; retryCell = baseCell / 2;
                        bool again;
                        try { again = compute_unit(); }
                        finally { retryDepth = 0; retryCell = 0; }
                        RetriedOnSelfIntersections = true;
                        if (!again && Cancelled() == false && ResultReason == "")
                            ResultReason = SelfIntersectingResult;
                        return again;
                    }
                }
            }
            // an input with volume that gives nothing is thinner than the cells (#1831): not a success
            if ((processed == null || processed.TriangleCount == 0) && has_volume(Mesh, bounds)) {
                ResultReason = EmptyResult;
                return false;
            }
            Result = processed;
            // the result is the certified contour only without the cleanup and the reduction
            bool postProcessed = CleanupResult || ReduceTolerance > 0 || parted;
            TopologyCertified = ContourTopologyCertified && !postProcessed;
            if (ContourTopologyCertified && postProcessed)
                TopologyCertificateStatus = ContouringCertificateStatus.PostProcessing;
            return true;
        }

        /// <summary>
        /// Two sheets of the contour can touch or nearly touch. Far from the origin, rounding then makes them cross, and a shape
        /// was refused only for where it stands. Only there (coordinates beyond a million cells): moves the corners of the crossing
        /// triangles a little (at most 1/1000 of the cell, three times at most) towards their neighbours, which lie on their own
        /// sheet. Returns true, with the mesh changed, if that leaves no self-intersection.
        /// </summary>
        internal static bool part_touching_sheets(DMesh3 mesh, double cellSize)
        {
            const int MaxPairs = 1000;          // more than this is not a matter of rounding
            AxisAlignedBox3d box = mesh.CachedBounds;
            if (Math.Max(box.Min.Abs.MaxAbs, box.Max.Abs.MaxAbs) <= 1e6 * cellSize)
                return false;                   // near the origin a crossing is in the shape, not in the rounding
            for (int round = 0; round <= 3; ++round) {
                List<Index2i> crossing = MeshRepairMetrics.self_intersection_pairs(mesh, MaxPairs);
                if (crossing.Count == 0)
                    return round > 0;
                if (round == 3 || crossing.Count >= MaxPairs)
                    return false;
                var corners = new HashSet<int>();
                foreach (Index2i pair in crossing) {
                    foreach (int t in new[] { pair.a, pair.b }) {
                        Index3i tri = mesh.GetTriangle(t);
                        corners.Add(tri.a);
                        corners.Add(tri.b);
                        corners.Add(tri.c);
                    }
                }
                var moved = new List<(int v, Vector3d p)>();
                foreach (int v in corners) {
                    Vector3d p = mesh.GetVertex(v), sum = Vector3d.Zero;
                    int n = 0;
                    foreach (int w in mesh.VtxVerticesItr(v)) {
                        sum += mesh.GetVertex(w) - p;
                        ++n;
                    }
                    double length = n > 0 ? sum.Length / n : 0;
                    if (length > 0)
                        moved.Add((v, p + (sum / n) * Math.Min(1, 1e-3 * cellSize / length)));
                }
                foreach (var (v, p) in moved)       // (after all targets are known: the order does not matter)
                    mesh.SetVertex(v, p);
            }
            return false;
        }

        /// <summary>
        /// After Compute() stopped on self-intersections (StoppedOnSelfIntersections): runs the skipped
        /// cleanup and reduction on Result, which is then what Compute() would have given without
        /// StopIfSelfIntersecting. Does nothing otherwise.
        /// </summary>
        public void FinishPostProcess()
        {
            if (StoppedOnSelfIntersections == false || Result == null)
                return;
            phase_timer.Restart();
            // in the frame of Compute() (the copy scaled to an extent in [1, 2)): the cleanup and the reduction are then what Compute() gives
            // without StopIfSelfIntersecting, bit for bit
            double s = finishScale;
            if (s != 1)
                MeshRepairMetrics.ScaleVertices(Result, s);
            cancelSeen = false;
            DMesh3 finished = WindingContouring.PostProcess(Result, CleanupResult, ReduceTolerance, UsedCellSize * s, Cancelled, end_phase);
            // a cancel (also one that the post-processing consumed) or an empty result of an input with volume: no result, as in Compute()
            bool cancelled = Cancelled();
            bool empty = cancelled == false && (finished == null || finished.TriangleCount == 0) && has_volume(Mesh, MeshRepairMetrics.TriangleBounds(Mesh));
            if (cancelled || empty) {
                Result = null;
                ResultReason = cancelled ? "cancelled" : EmptyResult;
                StoppedOnSelfIntersections = false;
                return;
            }
            Result = finished;
            if (s != 1 && Result != null)
                MeshRepairMetrics.ScaleVertices(Result, 1 / s);
            StoppedOnSelfIntersections = false;
            bool postProcessed = CleanupResult || ReduceTolerance > 0;
            TopologyCertified = ContourTopologyCertified && !postProcessed;
            if (ContourTopologyCertified && postProcessed)
                TopologyCertificateStatus = ContouringCertificateStatus.PostProcessing;
        }

        // the scale of the last Compute() (1: it ran on the mesh as it is), for FinishPostProcess
        double finishScale = 1;
        /// <summary> (tests) the power of two the last Compute() scaled the mesh by (1: it ran on the mesh as it was) </summary>
        internal double NormalizationScale { get { return finishScale; } }


        // the number of intersecting pairs the hole fill added to the contour of the last compute_grid (checked exactly, in the shifted frame; the
        // dual contouring there does not check the contour itself, so there is no 'known free' verdict to carry over)
        int gridFillIntersections;
        /// <summary> (tests) the intersecting pairs the exactly checked hole fill of the last Compute() added to the contour (grid path) </summary>
        internal int FillIntersections { get { return gridFillIntersections; } }
        /// <summary> (tests) keep a copy of the contour before the cleanup and the reduction in RawContour </summary>
        internal bool KeepRawContour;
        internal DMesh3 RawContour;


        static bool border_is_inside(DenseGrid3f grid, float iso)
        {
            for (int k = 0; k < grid.nk; ++k)
                for (int j = 0; j < grid.nj; ++j)
                    for (int i = 0; i < grid.ni; i += (j == 0 || k == 0 || j == grid.nj - 1 || k == grid.nk - 1) ? 1 : grid.ni - 1)
                        if (grid[i, j, k] >= iso)
                            return true;
            return false;
        }


        // winding number on a full grid (narrow band + propagation), then dual contouring or marching cubes
        DMesh3 compute_grid(double cellSize)
        {
            // The winding and distance grids put their origin at the bounding box min, so axis-aligned faces
            // on the bounding box (and faces at round coordinates, common in CAD data) land exactly on grid
            // nodes, where inside/outside is ambiguous. An unreferenced vertex slightly below the min shifts
            // the grid by an odd fraction of a cell; it does not change winding numbers or distances.
            // The grids store float positions: computed relative to the center (UTM coordinates).
            DMesh3 shifted = new DMesh3(Mesh);
            MeshEditor.RemoveUnusedVertices(shifted);       // (the grid spans all vertices)
            Vector3d center = shifted.CachedBounds.Center;
            MeshTransforms.Translate(shifted, -center);
            Vector3d low = shifted.CachedBounds.Min - cellSize * new Vector3d(0.1371, 0.2713, 0.3891);
            Vector3d high = shifted.CachedBounds.Max;
            shifted.AppendVertex(low);
            WindingContouring contouring_of(DMesh3 mesh) =>
                new WindingContouring(new DMesh3[] { mesh }, null, FastWindingBeta, UseExactWinding) {
                    Iso = WindingIso, MaxEdgeHits = MaxEdgeHits, CancelF = Cancelled
                };
            WindingContouring wc = contouring_of(shifted);

            // The grid ends two cells outside the mesh. In front of a large opening the iso surface of an open mesh
            // bulges further out and was cut off there: where a node on the border of the grid is still inside, pad the
            // grid (by unreferenced vertices, whole cells below the first one so the nodes stay where they are) and redo.
            // A bulge reaches about the size of the opening: at most twice the longest side of the mesh is added on each
            // side. How far it reaches is first looked up on a grid of 4 times the cell. No padding for a closed mesh, whose winding
            // number is 0 outside (unless some of its triangles run the other way: then the surface bulges there as in front of an opening;
            // only rough winding numbers at a tiny iso value reach its grid border), nor for an iso value of 0
            // or less, where the outside is inside.
            double cap = WindingIso > 0 && !(Mesh.IsClosed() && ExactMeshBoolean.IsWindingClosed(Mesh)) ? Math.Max(8, Math.Ceiling(2 * (high - low).MaxAbs / cellSize)) : 0;
            MeshWindingNumberGrid mwn;
            int evaluations = 0, nextPadding = 0;
            for (int padding = 0; ; padding = nextPadding) {
                mwn = new MeshWindingNumberGrid(wc.Meshes[0], wc.Spatials[0], cellSize);
                mwn.WindingIsoValue = (float)WindingIso;
                mwn.UseFastWindingNumber = !UseExactWinding;
                if (UseExactWinding && wc.Spatials[0].GetExactWindingCache().BoundaryCount == 0)
                    mwn.ComputeMode = MeshWindingNumberGrid.ComputeModes.FullGrid;
                mwn.CancelF = Cancelled;
                mwn.Compute();
                evaluations += mwn.WindingEvaluations;
                WindingEvaluations = evaluations;
                if (Cancelled())
                    return null;
                paddedNodes = padding == 0 ? 0 : (long)mwn.Grid.ni * mwn.Grid.nj * mwn.Grid.nk;
                if (cap == 0 || !border_is_inside(mwn.Grid, (float)WindingIso))
                    break;
                int next = (padding == 0) ? 8 : 2 * padding;
                if (padding == 0) {      // how far the bulge reaches, on a grid of 4 times the cell
                    for (; 2 * next <= cap; next *= 2) {
                        var probe = new DMesh3(shifted);
                        probe.AppendVertex(low - next * cellSize * Vector3d.One);
                        probe.AppendVertex(high + next * cellSize * Vector3d.One);
                        var cg = new MeshWindingNumberGrid(probe, contouring_of(probe).Spatials[0], 4 * cellSize) { WindingIsoValue = (float)WindingIso, UseFastWindingNumber = !UseExactWinding, BufferCells = 0, CancelF = Cancelled };
                        cg.Compute();
                        evaluations += cg.WindingEvaluations;
                        if (Cancelled())
                            return null;
                        if (!border_is_inside(cg.Grid, (float)WindingIso))
                            break;
                    }
                }
                Vector3d n = (high - low) / cellSize + (2 * next + 16) * Vector3d.One;
                if (next > cap || !(n.x * n.y * n.z <= (GridNodeLimitForTests > 0 ? GridNodeLimitForTests : DualContouring.MaxGridNodes)))
                    break;      // the contour is closed at the border, as before
                nextPadding = next;
                var padded = new DMesh3(shifted);
                padded.AppendVertex(low - next * cellSize * Vector3d.One);
                padded.AppendVertex(high + next * cellSize * Vector3d.One);
                wc = contouring_of(padded);
            }
            end_phase("winding");

            DenseGridTrilinearImplicit iso = new DenseGridTrilinearImplicit(mwn.Grid, mwn.GridOriginD, mwn.CellSize);
            iso.Outside = 0;    // default is a large value (meant for distance fields), but winding number 0 = outside
            AxisAlignedBox3d bounds = iso.Bounds();
            bounds.Expand(3 * cellSize);

            DMesh3 result;
            if (Method == Methods.DualContouring) {
                DualContouring dc = new DualContouring() {
                    Implicit = iso, IsoValue = WindingIso, Bounds = bounds, CellSize = cellSize, CancelF = Cancelled,
                    QEFEigenTolerance = DualContouring.LegacyQEFEigenTolerance,   // pinned: the default changed with ExactHermite, this caller has its own HermiteF
                    Simplify = false   // pinned: uniform output
                };
                dc.HermiteF = (Vector3d a, Vector3d b, Vector3d p, out Vector3d point, out Vector3d normal) =>
                    wc.Hermite(cellSize, a, b, p, out point, out normal);
                dc.Generate();
                result = dc.Mesh;
                if (result == null)
                    return null;    // cancelled
                NonManifoldTriangles = dc.NonManifoldTriangles;
                // the holes the contouring left are filled with the fill checked exactly (the dual contouring here does not resolve or check
                // self-intersections itself, so only the fill's own verdict is used): intersections added by the fill are known without a second check
                WindingContouring.FinishHoles(result, dc.NonManifoldTriangles, dc.SelfIntersectionFree, out gridFillIntersections);
            } else {
                MarchingCubes mc = new MarchingCubes() {
                    Implicit = iso, IsoValue = WindingIso, Bounds = bounds, CubeSize = cellSize,
                    RootMode = MarchingCubes.RootfindingModes.Bisection, RootModeSteps = 5, CancelF = Cancelled
                };
                mc.Generate();
                result = mc.Mesh;
                // MarchingCubes orients for "inside = less than iso" (distance fields), winding number is the opposite
                result.ReverseOrientation(false);
                NonManifoldTriangles = 0;
                gridFillIntersections = 0;
            }
            MeshTransforms.Translate(result, center);
            end_phase("contour");
            return result;
        }
    }
}
