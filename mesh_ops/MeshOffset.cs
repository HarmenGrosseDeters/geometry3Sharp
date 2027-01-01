// Copyright (c) geometry3Sharp contributors. Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    /// <summary>
    /// Offset (Distance &gt; 0) and inset (Distance &lt; 0) of a closed mesh by the Euclidean distance |Distance|: the boundary
    /// of the points whose signed distance sd to the input (positive outside) is at most Distance. Stage A1 of
    /// docs/design/MESH_OFFSET.md: dual contouring of the field F = Distance - sd on a regular grid, with Hermite data from the
    /// exact geometry of the input (the point of the offset surface on the grid edge and the direction to the nearest input
    /// point), so that the creases where two offset sheets meet stay sharp; the convex parts are round, as the offset surface is.
    ///
    /// Guarantees and reports (see the design note, section 6):
    ///   - closed and 2-manifold (manifold dual contouring with face vertices, DualContouring), checked: Status Failed otherwise;
    ///   - SelfIntersectionFree (reported, like BandCertified): true if the result has no self-intersections, decided exactly
    ///     by DualContouring (options A and B of docs/internal/design/DC_INTERSECTION_FREE.md and its exact check of the remaining
    ///     triangles); false if its repair could not remove every intersection (not seen in the tests and the benchmark), with
    ///     Status still Success. It is also false if a triangle that MeshRobustRepair.NotCleanReason calls degenerate is left (area below
    ///     1e-12 of the squared diagonal of the result's box; the quad splitting avoids them, another grid shift is tried first, #2211), so
    ///     true promises a clean solid (as far as NotCleanReason checks);
    ///   - the band (one side, proven): every point x of the result has |sd(x) - Distance| &lt;= BandDeviation. The bound comes from
    ///     the band certificate (CertifyBand): sd is 1-Lipschitz, so on a triangle within r of a point c it is within r of sd(c),
    ///     and sd(c) is enclosed by range-guarded hardware-double certified bounds (MO-1..MO-4, CTB-1/CTB-2) falling back to
    ///     interval arithmetic (ExactInterval) outside the normal double range; triangles whose bound exceeds the tolerance are
    ///     split for the check (the result is not changed). BandCertified says BandDeviation &lt;= BandTolerance, and that the offset surface is all there:
    ///     every point of it is within MissingBound &lt;= BandTolerance of the result (CheckMissingSurface; left out is the last bit of a tip, see MissingThinPoints), and that the result is SelfIntersectionFree.
    ///     The topology is measured, not proven (stage A2: the topology certificate);
    ///   - scale-free: the input is processed as a copy scaled by a power of two to an extent in [1, 2); grid and tolerances are
    ///     relative to |Distance|, so 2^k times the input and the distance gives 2^k times the result, bit for bit. At the ends
    ///     of the supported extent [2^-900, 2^900] the scaling can round coordinates that are tiny against the extent into the
    ///     subnormal range (by at most 2^-1075 of the extent, about 2^-175 absolute at the limit), the input on the way in and
    ///     the result on the way out; the band and the bit identity then hold for that perturbed mesh.
    ///   - position: a part whose box centre is beyond RecentreExtents (16) extents from the origin in a coordinate is offset on a
    ///     copy translated near the origin (exactly) and translated back, one rounding per coordinate, which BandDeviation includes
    ///     and after which SelfIntersectionFree is decided again on the returned coordinates. So far from the origin (eg UTM) the
    ///     result is the one near the origin translated, not one with the rounding of the position in every step (#1802: needle
    ///     triangles on creases). Parts nearer the origin are computed as before, bit for bit. The way back can still move a
    ///     near-collinear triple by half an ulp of the position, so far away a result without degenerate triangles is likely (all
    ///     the tested cases), not guaranteed (degenerate triangles are not promised, see below). It can also turn a fold that the
    ///     exact check allowed into an intersection (#1977: 4 of 141 offsets in the UTM frames, none at the origin): the contouring
    ///     is then repeated with another grid shift, up to four attempts: the first free result is returned, or else the first attempt's
    ///     (with SelfIntersectionFree false).
    ///
    /// Only the vertices of triangles are used: isolated vertices (in bounds, finiteness and the grid) are ignored.
    ///
    /// Input: a closed, consistently outward oriented mesh without self-intersections (the sign of sd comes from the exact
    /// ray-crossing parity of DMeshAABBTree3.IsInside, which is only meaningful for such meshes; repair others first, eg with
    /// MeshRobustRepair, or wrap them with MeshAlphaWrap). A closed mesh with some triangles wound the other way is offset as
    /// a copy wound outward (#3930; the caller's mesh is not changed). Open meshes (NotClosed) and inside-out ones (negative volume,
    /// InsideOut) are refused, and so is an input whose winding number is outside {0, 1} somewhere (Status InvalidInput, #1832: it
    /// overlaps itself or nests a shell in one of the same orientation; the parity sign would make a cavity there). Self-intersections
    /// that are only contacts (touching parts) are accepted.
    ///
    /// Not promised: triangle quality. Degenerate (zero-area) triangles were measured in 1 of 32 benchmark cases (the chamfer inset
    /// at a cell of |Distance| / 8: three dual contouring vertices on a crease line in one triangle) until DualContouring's quad
    /// split avoided them (#800; 0 of 32 since); a quad whose both splits are degenerate can still give one. They do not affect
    /// the guarantees above, but MeshRobustRepair.NotCleanReason reports them.
    ///
    /// Features of the offset surface narrower than about a cell (RelativeCellSize * |Distance|) can be lost or merged, as in any
    /// grid contouring; an inset deeper than half the thickness of a part removes it. Status Empty means that nothing is left: it is proven
    /// from the distances at the grid nodes (an inset removes the part if no node of the input is as far from its surface as the inset less
    /// 0.866 cells), or by a search on cubes for the deepest point of the input (MeshOffsetEmptyProof.cs, #3201). If a part thinner than about a cell may be left between the nodes (#1597), nothing was found and that search has no proof either, the cell is
    /// halved up to 2 times (within MaxGridNodes and MaxRefinementNodes for the dense grid, which bound the work; a halving beyond them runs on the sparse grid only where the retry below does not run (#2625): the case returned Empty before, and nothing else runs more than
    /// the first grid; only the all-empty case is refined: a thin part lost next to a thick one found stays Success), where the retry below runs instead of a sparse halving, that halving is tried first for an emptiness proof alone (no mesh is taken from it; #3147); and if it is still not decided, one grid at a quarter of the last cell runs if it fits MaxGridNodes (RetryAtSuggestedCell; MaxRefinementNodes does not apply to it, so up to MaxGridNodes nodes, about 1.1 GB at the default); only if that cannot decide either, or does not fit, the status is NotResolved with a SuggestedCellSize, which does not prove that the part is gone.
    /// Usage: set the fields, call Compute(), read Result and the reports. Compute() can be called again after changes.
    /// </summary>
    public partial class MeshOffset
    {
        public enum Status
        {
            /// <summary> Result is set: closed and manifold; see SelfIntersectionFree and BandCertified </summary>
            Success,
            /// <summary>
            /// null or empty mesh, non-finite coordinates, an extent outside [2^-900, 2^900], or (#1832) a closed mesh whose winding
            /// number is outside {0, 1} somewhere: it overlaps itself (eg two overlapping solids appended into one mesh) or a shell
            /// lies inside another of the same orientation, or a component is inside out next to a larger one (winding -1; the
            /// total volume is still positive). Resolve it first (ExactMeshBoolean.Resolve, MeshRobustRepair); touching parts
            /// (contacts, winding 0 and 1 only), cavities and separate parts are accepted
            /// </summary>
            InvalidInput,
            /// <summary> the mesh has boundary edges </summary>
            NotClosed,
            /// <summary> the closed mesh has a negative volume (its triangles face inward) </summary>
            InsideOut,
            /// <summary> Distance zero, not finite or above 2^900 in magnitude, RelativeCellSize / CellSize out of range (CellSize NaN or -infinity included), BandTolerance not finite </summary>
            InvalidParameters,
            /// <summary> the dense grid would have more than MaxGridNodes nodes and the sparse band (narrow-band grid, #2624) more than MaxStoredNodes (or an axis has more than 2^21 cells, or a pruning level is too large) </summary>
            GridTooLarge,
            /// <summary> nothing is left: the inset is beyond the thickness of the part (proven from the distances at the grid nodes or by a search on cubes, see NotResolved for the case that is not) </summary>
            Empty,
            /// <summary> the contour is not closed and manifold (left-out polygons, NonManifoldTriangles) or not finite; Result kept for diagnostics </summary>
            Failed,
            /// <summary> CancelF returned true (during the repair of RefineMissingSurface: Success with the result so far, see SurfaceComplete) </summary>
            Cancelled,
            /// <summary> not resolved at this grid: the inset may have left a part thinner than the grid between the nodes (the distances at the nodes cannot exclude it) and two halvings of the cell and the retry at the suggested cell (RetryAtSuggestedCell) did not find it, or a refinement would exceed MaxGridNodes, MaxRefinementNodes or MaxStoredNodes (RefinementLimited), or the retry grid would exceed MaxStoredNodes (sparse) or MaxGridNodes (dense): try SuggestedCellSize (with a larger MaxGridNodes). Empty, in contrast, means that nothing is left (proven from the distances at the nodes) </summary>
            NotResolved,
            /// <summary> Compute() returns false and Result is set, for a caller that can use it: a part of the offset surface is missing that is farther than |Distance| from it (MissingDistance), eg a whole wall. Its other outputs are those of Success. Needs CheckMissingSurface </summary>
            LargePartMissing
        }

        /// <summary> the input: closed, outward, free of self-intersections (see the class comment) </summary>
        public DMesh3 Mesh;
        /// <summary> the offset distance, positive outward, negative inward </summary>
        public double Distance;
        /// <summary> grid cell in mesh units; if 0 or negative, RelativeCellSize * |Distance| (NaN and -infinity are InvalidParameters). Must be at most |Distance| / 2 </summary>
        public double CellSize = 0;
        /// <summary> grid cell as a fraction of |Distance| when CellSize is not set, in (0, 0.5] (default 1/4) </summary>
        public double RelativeCellSize = 0.25;
        /// <summary> the band the certificate tries to reach, in mesh units; if not positive, half the cell size </summary>
        public double BandTolerance = 0;
        /// <summary> how often a result triangle is split (into 4) for the band certificate before its bound is taken as it is; negative is InvalidParameters </summary>
        internal int MaxBandSplitDepth = 6;
        /// <summary>
        /// Opt-in (default 0 = disabled, #3134 K4 Step 1): extra split levels (up to depth 12) allowed strictly on qualifying
        /// depth-0 failing leaves (all centre &lt;= tol, at most 64 + tris/50 triangles, single reused collector, per-call budget
        /// 524288 evaluations — up to 4 calls per Compute() with RefineUncertified, more with FallbackToFinerCell — and CancelF). Negative is InvalidParameters. With default 0, output matches master bit for bit and agrees
        /// with CertifyBand at the same split depth. When &gt; 0, BandCertified / BandDeviation / UncertifiedTriangles can
        /// tighten, RefineUncertified and FallbackToFinerCell may produce a different mesh, and CertifyBand still uses extraCertDepth = 0.
        /// </summary>
        public int ExtraCertifyDepth = 0;
        /// <summary>
        /// The dense grid runs while it has at most this many nodes (and 2^28); above that the narrow-band (sparse) grid runs (#2624), bounded by MaxStoredNodes instead. About 17 bytes per node are alive together (distance, field,
        /// side) plus the contouring's cells: about 1.1 GB at the default 64 million. Grids above 2^28 nodes (2 GB of doubles, the
        /// array limit of net48 without gcAllowVeryLargeObjects) or above 2^31 nodes along an axis are always refused.
        /// </summary>
        public long MaxGridNodes = 64000000;
        /// <summary>
        /// The sparse grid (where the dense one exceeds MaxGridNodes) refuses a band with more stored nodes than this (GridTooLarge); no pruning level may keep more cells than this either (a memory guard).
        /// A stored node costs about 60 bytes in the sparse phase and about 430 bytes with the contouring (measured, #2679): the default of 10 million is about 4 GB at most. Never more than 2^27 - 16 (the arrays stay below the 2 GB limit of net48); a pruning level that keeps more than 2^24 cells is refused too (its arrays need about 136 bytes per kept cell at the peak).
        /// </summary>
        public long MaxStoredNodes = 10000000;
        /// <summary>
        /// How often the cell is halved (8 times the nodes each) when nothing was found at the grid but the distances at the nodes cannot exclude a part thinner
        /// than the grid between them (an inset leaving a part thinner than about a cell, #1597): the first grid is the same for every input, and only
        /// that case runs further, while the dense grid stays within MaxGridNodes and MaxRefinementNodes; a halving beyond them runs on the sparse grid (at most min(MaxStoredNodes, MaxRefinementNodes) stored nodes, #2625) only where the dense retry at the suggested cell does not run. 0 (or less) switches it off (NotResolved at once). UsedCellSize is the final cell.
        /// </summary>
        internal int MaxCellRefinements = 2;
        /// <summary>
        /// The largest grid (nodes) a refinement may run on (default 4 million: 8 times the nodes of the grid before it, so a first grid of up to 500000 nodes
        /// is refined once; the repro of #1597 needs about 130000 nodes and takes 0.1 to 0.3 s). A dense refinement above it is not run: it runs on the sparse grid (at most
        /// min(MaxStoredNodes, MaxRefinementNodes) stored nodes) where the dense retry at the suggested cell does not run, else NotResolved with
        /// SuggestedCellSize and RefinementLimited. It bounds the cost of an inset that is really empty but looks like a thin part: without it the work is
        /// 1 + 8 + 64 first grids (12.9 s for a first grid of 0.4 million nodes). Worst case with the default: a first grid of 500000 nodes, then
        /// one of 4 million; the retry and the sparse grids add up to MaxStoredNodes stored nodes (about 4 GB with the contour; the contouring of millions of nodes takes tens of seconds, #2724). Independent of MaxGridNodes, which caps every grid.
        /// </summary>
        public long MaxRefinementNodes = 4000000;
        /// <summary>
        /// When the halvings above end without a decision (NotResolved), the grid is built once more at the suggested cell (a quarter of the last one, 64 times the nodes) if
        /// that grid fits MaxGridNodes, else on the sparse grid within MaxStoredNodes (MaxRefinementNodes does not apply to this last step: it exists to keep the repeated halvings cheap, and this is one grid). The
        /// answer then is Empty (proven from its nodes), a result of the finer grid, or, if even that grid cannot decide, NotResolved. false: NotResolved at once, as before. RetriedAtSuggestedCell reports the retry.
        /// </summary>
        public bool RetryAtSuggestedCell = true;
        /// <summary> the last grid was the retry at the suggested cell (RetryAtSuggestedCell) </summary>
        public bool RetriedAtSuggestedCell;
        /// <summary> with Status.NotResolved: the refinement stopped at MaxGridNodes, MaxRefinementNodes or MaxStoredNodes, not after the two halvings (SuggestedCellSize may then give GridTooLarge: raise the limit, or accept the coarser cell); false after a retry at the suggested cell, which MaxRefinementNodes does not limit </summary>
        public bool RefinementLimited;
        public bool UseParallel = true;
        /// <summary>
        /// #1802: a coordinate of the input's box centre beyond this many extents of the part from the origin is recentred: the
        /// offset is computed on a copy translated near the origin and translated back (one rounding per coordinate), so the result
        /// does not depend on the position. 16: inputs near their own size from the origin keep the computation of before, bit for bit
        /// </summary>
        internal const double RecentreExtents = 16;
        /// <summary>
        /// (tests) a limit used instead of RecentreExtents on this thread if positive (+infinity: never recentre, the computation
        /// of before #1802), so that a test can compare both paths in one process. Thread-local: other threads are not affected
        /// </summary>
        [ThreadStatic] internal static double RecentreExtentsForTests;
        /// <summary> asked during Compute(), also from several threads at once. The first true ends the run; later answers do not count </summary>
        public Func<bool> CancelF = () => false;

        /// <summary> the offset surface (a new mesh), null unless Success, LargePartMissing or Failed </summary>
        public DMesh3 Result;
        public Status ResultStatus;
        /// <summary> no two triangles of Result intersect except in shared vertices and edges (decided exactly) </summary>
        public bool SelfIntersectionFree;
        /// <summary>
        /// Result and the offset surface are within BandTolerance of each other, proven both ways: BandDeviation &lt;= BandTolerance (Result is near the offset) and
        /// SurfaceComplete (no part of the offset is missing in Result, except as MissingThinPoints says); and Result does not cross itself (SelfIntersectionFree). If false on a Success: where UncertifiedTriangles is above 0, turn on RefineUncertified (off by default); where SurfaceComplete is false, raise MaxMissingRefineCells or use a smaller cell and compare MissingBound
        /// </summary>
        public bool BandCertified;
        /// <summary> proven: |sd(x) - Distance| &lt;= BandDeviation for every point x of Result, in mesh units </summary>
        public double BandDeviation = double.PositiveInfinity;
        /// <summary> result triangles whose band bound, after 6 splits, is above BandTolerance </summary>
        public int UncertifiedTriangles;
        /// <summary>
        /// Opt-in (default false, #2623): when the result is not band certified, the cells around the uncertified triangles are contoured again at half the cell, and, if some
        /// are still uncertified, those cells and the earlier rounds' at a quarter and an eighth of it (three rounds at most; the transition to the coarse cells is that of DualContouring.SetRefinement) and the refined result is kept only if it is closed and manifold, no
        /// worse in SelfIntersectionFree and degenerate triangles, and has a lower BandDeviation (or the same with fewer uncertified triangles). BandTolerance stays
        /// that of the requested cell (half of it by default), so a refined result certifies where the finer cells bring the bound below it. Changes the output
        /// only where it is on and the result was not certified. RefinedCells is the number of coarse cells refined in a kept result.
        /// Turn it on where a result is not certified and FinerCellStatus is GridTooLarge (FallbackToFinerCell's grid did not fit): refining only some cells can still certify and complete it.
        /// </summary>
        public bool RefineUncertified;
        /// <summary>
        /// On by default (#4492): when the result is Success but still not band certified (after RefineUncertified, if that is on), the offset is computed once more
        /// on a grid of half the cell (CellSize or RelativeCellSize halved, up to 8 times the nodes) with the tolerance of the requested cell (BandTolerance, or half the
        /// requested cell), and that result replaces the first only if it is Success, within the band (BandDeviation at most BandTolerance), closed and manifold, no worse in
        /// SelfIntersectionFree and not less complete: SurfaceComplete, or else the first result is not SurfaceComplete either and MissingBound does not grow. A first result
        /// that is within the band and only lacks surface (or crosses itself) is replaced only by a certified one, or by one whose MissingBound is at most half as large. A grid
        /// over MaxGridNodes / MaxStoredNodes, a lack of memory, a cancel or a finer result that fails one of these leave the first result as it was (FinerCellUsed false). It takes time only where the first
        /// result is not certified: mostly 2 to 3 times as long there, single models with thin walls everywhere take minutes and several GB. UsedCellSize and the
        /// refine outputs then describe the finer result. Changes the output only where it is on and the result was not certified.
        /// </summary>
        public bool FallbackToFinerCell = true;
        /// <summary> with FallbackToFinerCell: the result is that of the grid of half the cell </summary>
        public bool FinerCellUsed;
        /// <summary> with FallbackToFinerCell: the second computation was made (the first result was Success and not certified, no cancel; with CheckMissingSurface off: not within the band) </summary>
        public bool FinerCellTried;
        /// <summary> with FinerCellTried: the status of the second computation (GridTooLarge where its grid was over the node limits or the memory ran out; Success does not mean it was kept, see FinerCellUsed) </summary>
        public Status FinerCellStatus;
        /// <summary>
        /// Opt-in (default false, #2623/#2624, owner decision 2026-12-12): when the first computation ends in GridTooLarge (the grid of the requested cell is over MaxGridNodes /
        /// MaxStoredNodes) and the requested cell is finer than half of |Distance|, the offset is computed once more with the coarsest cell the algorithm allows, half of
        /// |Distance| (RelativeCellSize 0.5), with the same limits. A Success result of that run replaces the failure and CoarserCellUsed is true; its UsedCellSize is the coarse cell, and
        /// its BandTolerance is the requested BandTolerance, or else half of that coarse cell, so BandCertified and BandDeviation are honest for the coarse grid
        /// (a deviation up to a quarter of |Distance| is certified by default): a coarse result can miss features narrower than a cell. Any other status of the second run leaves
        /// GridTooLarge as it was. FallbackToFinerCell does not run on a coarse result. Changes the output only where it is on and the first status was GridTooLarge.
        /// </summary>
        public bool AllowCoarserCell;
        /// <summary> with AllowCoarserCell: the result is that of the coarse grid (cell half of |Distance|) </summary>
        public bool CoarserCellUsed;
        /// <summary> with AllowCoarserCell: the second computation was made (the first status was GridTooLarge, the cell was finer than half of |Distance|, no cancel) </summary>
        public bool CoarserCellTried;
        /// <summary> with CoarserCellTried: the status of the second computation (Success means the result was kept, see CoarserCellUsed) </summary>
        public Status CoarserCellStatus;
        /// <summary> with RefineUncertified: coarse cells refined in the result (0: not refined, or the refined result was not kept) </summary>
        public int RefinedCells;
        /// <summary> with RefineUncertified: coarse cells flagged around the uncertified triangles in the last Compute(), kept or not (0: not tried) </summary>
        public int RefineFlaggedCells;
        /// <summary> with RefineUncertified: the rounds kept in the result (0, 1: half the cell, 2: a quarter, 3: an eighth, around the cells still uncertified) </summary>
        public int RefineRounds;
        /// <summary> with RefineUncertified: why the last round's result was not kept (empty if it was kept or no round ran): "not closed or non-manifold", "self-intersecting", "degenerate triangle", "bound not lower", "node limit"; with RefineMissingSurface also "work limit", "not less missing" </summary>
        public string RefineRejectReason = "";
        /// <summary> the cell size used, in mesh units </summary>
        public double UsedCellSize;
        /// <summary> with Status.NotResolved: a cell size (a quarter of the last one) at which to try again, 0 otherwise; a part thinner than it can still be missed </summary>
        public double SuggestedCellSize;
        /// <summary> polygons the contouring left out (Result then has holes and the status is Failed) </summary>
        public int NonManifoldTriangles;
        /// <summary> ms per phase of the last Compute() </summary>
        public Dictionary<string, long> PhaseMilliseconds = new Dictionary<string, long>();

        /// <summary>
        /// solid parts that Mesh stores with both sides of every triangle (files made for renderers have them, #3729) cancel to nothing in the winding number. true (default): the operation uses a copy
        /// with the side that faces out of each such part, as SolidBooleanPipeline.DoubledPartsMode does. false: the mesh as given
        /// </summary>
        public bool ReadOneSide = true;
        /// <summary> the parts of Mesh that are stored with both sides, or null if there are none. With UnclearSides look at the result: a solid may be missing in it; with NestedParts a hollow space may be filled </summary>
        public SolidBooleanDoubledInput DoubledInput { get; private set; }

        public MeshOffset(DMesh3 mesh, double distance)
        {
            Mesh = mesh; Distance = distance;
        }

        // an odd fraction of a cell, so that faces at round coordinates (CAD data) do not land on grid nodes (as WindingContouring)
        static readonly Vector3d GridShift = new Vector3d(0.1371, 0.2713, 0.3891);
        // the shifts of the repeated attempts (see Compute): other odd fractions of a cell, so another grid and another contour
        static readonly Vector3d[] GridShifts = {
            GridShift, new Vector3d(0.2893, 0.4417, 0.1259), new Vector3d(0.4631, 0.0873, 0.3347), new Vector3d(0.0911, 0.3769, 0.4723) };
        int gridAttempt;
        bool wayBackBroke;
        bool innerRun;              // (a second run inside Compute: its caller compares what is missing)
        /// <summary> (tests) the attempts of the last Compute(): 1, or more where the way back from a far position made an intersection-free contour self-intersecting </summary>
        internal int Attempts;
        /// <summary> (tests) the most attempts of Compute (4, the number of grid shifts) </summary>
        internal int MaxAttempts = 4;
        /// <summary> (internal) the area floor of the quad splitting for a box of this squared diagonal: the threshold of NotCleanReason (1e-12 of it), see Compute </summary>
        internal static double AreaFloorFor(double squaredDiagonal) { return 1e-12 * squaredDiagonal; }
        /// <summary> (tests) false: the quad splitting gets no area floor (#2211), as before; a degenerate triangle left then makes SelfIntersectionFree false </summary>
        internal bool UseAreaFloor = true;

        /// <summary> (tests) true: the first attempt counts as having broken on the way back and no later attempt is free and refined, so the first attempt's result is restored (Snapshot) </summary>
        internal bool ForceRetryForTests;
        bool suppressRefine, suppressMissing, suppressSteps;
        bool bandWithin;            // BandDeviation <= BandTolerance: the band side of BandCertified

        /// <summary> (tests) fine cells (sign change on a fine cell) of the last refinement round tried, by RefineUncertified </summary>
        internal int RefineFineCells;

        public bool Compute()
        {
            // a yes of CancelF counts for the whole run, whatever it answers later: a phase that it ended leaves an unfinished state, and the next one must not go on from there
            Func<bool> asked = CancelF;
            bool yes = false;
            Func<bool> kept = () => { if (!yes && asked()) yes = true; return yes; };
            CancelF = kept;
            DMesh3 given = Mesh;
            var read = new DoubledPartsReading(given, ReadOneSide);
            DoubledInput = read.Doubled;
            Mesh = read.Mesh;
            try {
                Error = "";
                failedWith = Status.Success;
                suppressRefine = suppressMissing = suppressSteps = false;      // (an exception of CancelF can have left one set)
                bool ok = compute_all();
                if (ok && !innerRun && ResultStatus == Status.Success && MissingDistance > Math.Abs(Distance))
                    ok = fail(Status.LargePartMissing);
                if (!ok)
                    Error = failedWith == ResultStatus && failedBecause != null ? failedBecause : describe(ResultStatus);
                return ok;
            } finally {
                Mesh = given;
                if (CancelF == kept) CancelF = asked;
            }
        }

        /// <summary> "" after a true Compute(), otherwise why it was false, in words (ResultStatus is the same as a value) </summary>
        public string Error { get; private set; } = "";
        const string OverlapRefusal = "the mesh overlaps itself, or a shell lies inside another of the same orientation: resolve an overlap first, eg with MeshRobustRepair; remove the inner shell, or reverse its orientation (ReverseOrientation) if it is meant as a hollow space";
        Status failedWith; string failedBecause;     // (the last fail(), whose reason holds only where its status is the one that stands)

        static string describe(Status status)
        {
            switch (status) {
                case Status.InvalidInput: return "invalid input";
                case Status.NotClosed: return "the mesh has boundary edges: close it first, eg with MeshRobustRepair";
                case Status.InsideOut: return "the mesh has a negative volume (its triangles face inward; ReverseOrientation turns them)";
                case Status.InvalidParameters: return "invalid parameters: Distance must be finite, not zero and at most 2^900, CellSize at most half of |Distance| or RelativeCellSize in (0, 0.5], MaxBandSplitDepth and ExtraCertifyDepth not negative, BandTolerance finite";
                case Status.GridTooLarge: return "the grid would be above MaxGridNodes and MaxStoredNodes: use a larger CellSize or raise the limits";
                case Status.Empty: return "nothing is left: the inset is beyond the thickness of the part";
                case Status.Failed: return "the contour is not closed and manifold, or not finite (Result is kept for diagnostics)";
                case Status.Cancelled: return "cancelled";
                case Status.LargePartMissing: return "a part of the offset surface is missing farther than |Distance| from Result (MissingDistance): use a smaller cell or raise MaxMissingRefineCells";
                case Status.NotResolved: return "not resolved at this grid: try SuggestedCellSize (with a larger MaxGridNodes)";
                default: return "the offset failed";
            }
        }

        bool compute_all()
        {
            FinerCellUsed = false; FinerCellTried = false; FinerCellStatus = Status.Success;
            CoarserCellUsed = false; CoarserCellTried = false; CoarserCellStatus = Status.Success;
            bool ok = compute_attempts();
            if (!ok && AllowCoarserCell && ResultStatus == Status.GridTooLarge && !CancelF())
                ok = coarser_cell_retry();
            if (ok && !CoarserCellUsed && FallbackToFinerCell && ResultStatus == Status.Success && Result != null && finer_cell_can_help() && !CancelF())
                finer_cell_fallback();
            return ok;
        }

        // (AllowCoarserCell) the same offset on the coarsest grid the algorithm allows (cell half of |Distance|) after a GridTooLarge; kept if it is Success
        bool coarser_cell_retry()
        {
            var sw = System.Diagnostics.Stopwatch.StartNew();
            double ad = Math.Abs(Distance);
            bool finer = CellSize > 0 ? CellSize < 0.5 * ad : RelativeCellSize < 0.5;
            if (!finer || !(RelativeCellSize > 0 || CellSize > 0)) return false;
            var o = new MeshOffset(new DMesh3(Mesh), Distance) {      // (Mesh is read already)
                ReadOneSide = false, innerRun = true, FallbackToFinerCell = false,
                CellSize = 0, RelativeCellSize = 0.5, BandTolerance = BandTolerance, MaxBandSplitDepth = MaxBandSplitDepth, ExtraCertifyDepth = ExtraCertifyDepth,
                MaxGridNodes = MaxGridNodes, MaxStoredNodes = MaxStoredNodes, MaxCellRefinements = MaxCellRefinements,
                MaxRefinementNodes = MaxRefinementNodes, RetryAtSuggestedCell = RetryAtSuggestedCell, UseParallel = UseParallel, CancelF = CancelF,
                RefineUncertified = RefineUncertified, CheckMissingSurface = CheckMissingSurface, RefineMissingSurface = RefineMissingSurface, MaxMissingRefineCells = MaxMissingRefineCells, GradedRounds = GradedRounds };
            CoarserCellTried = true;
            bool okc = o.Compute();
            CoarserCellStatus = o.ResultStatus;
            // (the guards after Success are the acceptance contract, as in finer_cell_fallback: a Success result is closed and manifold (checked, else Failed), so no known input
            // reaches them and no test covers them without a hook)
            if (!okc || o.ResultStatus != Status.Success || o.Result == null || o.NonManifoldTriangles != 0 || !o.Result.IsClosed()) return false;
            long firstMs = 0; foreach (var kv in PhaseMilliseconds) firstMs += kv.Value;
            new Snapshot(o).Restore(this);
            PhaseMilliseconds["first"] = firstMs;
            PhaseMilliseconds["coarser"] = sw.ElapsedMilliseconds;
            CoarserCellUsed = true;
            return true;
        }

        // (without CheckMissingSurface nothing is certified, whatever the cell is: then only triangles off the band count)
        bool finer_cell_can_help()
        {
            if (!bandWithin) return UncertifiedTriangles > 0;
            return CheckMissingSurface && (!SelfIntersectionFree || !SurfaceComplete);
        }

        // (FallbackToFinerCell) the same offset on a grid of half the cell with the tolerance of the requested cell; kept only if it is within the band and lacks no more surface,
        // and in place of a result that is within the band already only if it is certified or the farthest missing part is at most half as far (four times the triangles for a small part
        // of what was missing is no gain)
        const double MuchLess = 0.5;
        void finer_cell_fallback()
        {
            var sw = System.Diagnostics.Stopwatch.StartNew();
            double tol = (BandTolerance > 0) ? BandTolerance : 0.5 * UsedCellSize;
            var o = new MeshOffset(new DMesh3(Mesh), Distance) {      // (Mesh is read already)
                ReadOneSide = false, innerRun = true, FallbackToFinerCell = false,
                CellSize = CellSize > 0 ? 0.5 * CellSize : 0, RelativeCellSize = 0.5 * RelativeCellSize, BandTolerance = tol, MaxBandSplitDepth = MaxBandSplitDepth, ExtraCertifyDepth = ExtraCertifyDepth,
                MaxGridNodes = MaxGridNodes, MaxStoredNodes = MaxStoredNodes, MaxCellRefinements = MaxCellRefinements,
                MaxRefinementNodes = MaxRefinementNodes, RetryAtSuggestedCell = RetryAtSuggestedCell, UseParallel = UseParallel, CancelF = CancelF, CheckMissingSurface = CheckMissingSurface, RefineMissingSurface = RefineMissingSurface, MaxMissingRefineCells = MaxMissingRefineCells, GradedRounds = GradedRounds };
            FinerCellTried = true;
            bool okf;
            try {
                FinerRunForTests?.Invoke();
                okf = o.Compute();
            } catch (Exception e) when (OutOfMemory(e)) { FinerCellStatus = Status.GridTooLarge; return; }      // (the first result needed a fraction of it and is there)
            FinerCellStatus = o.ResultStatus;
            // (the two guards below are the acceptance contract; a Success result is closed and manifold, so no known input reaches the first; a finer
            // result that self-intersects where the first is free is made with a hook: MeshOffsetRefineUncertifiedTests.SelfIntersectingRefinedMesh_IsRefused)
            if (!okf || o.ResultStatus != Status.Success || o.Result == null || !o.bandWithin || o.NonManifoldTriangles != 0 || !o.Result.IsClosed()) return;
            if (SelfIntersectionFree && !o.SelfIntersectionFree) return;
            // (the band side says nothing about surface that is missing: the finer run has the same limit of the repair on smaller cells and can lose what the first had)
            if (!o.SurfaceComplete && (SurfaceComplete || o.MissingBound > MissingBound)) return;
            if (bandWithin && !o.BandCertified && !(o.MissingBound <= MuchLess * MissingBound)) return;
            long firstMs = 0; foreach (var kv in PhaseMilliseconds) firstMs += kv.Value;
            new Snapshot(o).Restore(this);
            PhaseMilliseconds["first"] = firstMs;
            PhaseMilliseconds["fallback"] = sw.ElapsedMilliseconds;
            FinerCellUsed = true;
        }

        internal Action FinerRunForTests, RepairForTests;      // (tests) called where the second run, and the repair of missing surface, start

        // (a parallel loop wraps what its threads throw)
        static bool OutOfMemory(Exception e)
        {
            var all = e as AggregateException;
            return e is OutOfMemoryException || (all != null && all.Flatten().InnerExceptions.All(OutOfMemory));
        }

        bool compute_attempts()
        {
            // Far from the origin the contour is made near it and translated back (position, class comment): the rounding of the way back (half an ulp of the
            // position) can turn a fold that the exact check allowed (two triangles within the rounding of each other) into an intersection, in some frames only
            // (#1977: 4 of 141 offsets in the UTM frames, none at the origin). Then the contouring is repeated with another grid shift, up to 4 attempts in all: the
            // first that is free is returned, or else the first attempt's result (a contour that succeeds with SelfIntersectionFree false is better than one that
            // does not resolve on another grid). Nothing changes where the contour is made at its own position.
            // With RefineMissingSurface the finer cells can be what breaks. Each such attempt then also leaves its contour without them, checked on the way back like the
            // other (unrepaired). After two of them (or the last attempt) the first grid whose contour without finer cells is free is returned, so that the result is no
            // worse in SelfIntersectionFree than with the option off; a time limit that ends in a later attempt still finds it.
            Snapshot first = null, plain = null;
            int refined = 0, attempts = Math.Min(MaxAttempts, GridShifts.Length), next = 0;      // (next: the first grid without a contour that has no finer cells)
            for (int attempt = 0; ; ++attempt) {
                gridAttempt = attempt; wayBackBroke = false; unrepaired = null;
                suppressRefine = ForceRetryForTests && attempt > 0;
                bool ok = compute_once();
                if (ForceRetryForTests) { if (attempt == 0) wayBackBroke = true; else SelfIntersectionFree = false; }
                Attempts = attempt + 1;
                if (MissingRefineFactor > 1) ++refined;
                if (attempt == 0) {
                    if (!(ok && wayBackBroke))
                        return ok;
                    first = new Snapshot(this);
                } else if (ok && SelfIntersectionFree)
                    return true;
                if (next == attempt && (MissingRefineFactor == 1 || unrepaired != null)) ++next;
                if (plain == null && unrepaired != null && unrepaired.Free) plain = unrepaired;
                unrepaired = null;
                if (attempt + 1 >= attempts || refined >= MaxRefinedAttempts || (plain != null && CancelF())) break;
            }
            if (refined > 0) {
                suppressMissing = true;
                for (int g = next; g < attempts && plain == null && !CancelF(); ++g) {
                    gridAttempt = g;
                    if (compute_once() && SelfIntersectionFree) plain = new Snapshot(this);
                }
                suppressMissing = false;
            }
            // (the time ended before there was a result free of crossings: not a crossing one that nobody asked for)
            if (plain == null && (refined > 0 || first.RepairCut) && CancelF()) { reset_results(); return fail(Status.Cancelled); }
            (plain ?? first).Restore(this);
            if (plain != null) RefineRejectReason = CancelF() ? Cut : "self-intersecting";
            return true;
        }
        Snapshot unrepaired;      // of the attempt in work: its result without the finer cells of RefineMissingSurface, where that with them is not free after the way back
        const int MaxRefinedAttempts = 2;
        const string Cut = "cancelled";      // (RefineRejectReason: CancelF ended the repair of missing surface)

        // the results of an attempt
        sealed class Snapshot
        {
            Status status; DMesh3 result; bool selfFree, bandCertified; double bandDeviation; int uncertified, nonManifold, refinedCells, flaggedCells, rounds; double usedCell, suggestedCell; bool limited, retried, usedSparse; long storedNodes; int fineCells, pointsChecked, missingPoints, missingThin, missingFactor, openPatches; double missingDistance, missingBound, thinDistance; bool surfaceComplete, within; string rejectReason;
            Dictionary<string, long> phases;
            public bool RepairCut { get { return rejectReason == Cut; } }
            public bool Free { get { return status == Status.Success && selfFree; } }
            public Snapshot(MeshOffset o)
            {
                status = o.ResultStatus; result = o.Result; selfFree = o.SelfIntersectionFree; bandCertified = o.BandCertified; bandDeviation = o.BandDeviation;
                uncertified = o.UncertifiedTriangles; nonManifold = o.NonManifoldTriangles; usedCell = o.UsedCellSize; suggestedCell = o.SuggestedCellSize; limited = o.RefinementLimited; retried = o.RetriedAtSuggestedCell; refinedCells = o.RefinedCells; flaggedCells = o.RefineFlaggedCells; rounds = o.RefineRounds; rejectReason = o.RefineRejectReason; usedSparse = o.UsedSparseGrid; storedNodes = o.SparseStoredNodes; fineCells = o.RefineFineCells;
                pointsChecked = o.OffsetPointsChecked; missingPoints = o.MissingPoints; missingThin = o.MissingThinPoints; thinDistance = o.MissingThinDistance; missingDistance = o.MissingDistance; missingFactor = o.MissingRefineFactor; missingBound = o.MissingBound; surfaceComplete = o.SurfaceComplete; within = o.bandWithin; openPatches = o.OpenPatches;
                phases = new Dictionary<string, long>(o.PhaseMilliseconds);
            }
            public void Restore(MeshOffset o)
            {
                o.ResultStatus = status; o.Result = result; o.SelfIntersectionFree = selfFree; o.BandCertified = bandCertified; o.BandDeviation = bandDeviation;
                o.UncertifiedTriangles = uncertified; o.NonManifoldTriangles = nonManifold; o.UsedCellSize = usedCell; o.SuggestedCellSize = suggestedCell; o.RefinementLimited = limited; o.RetriedAtSuggestedCell = retried; o.RefinedCells = refinedCells; o.RefineFlaggedCells = flaggedCells; o.RefineRounds = rounds; o.RefineRejectReason = rejectReason; o.UsedSparseGrid = usedSparse; o.SparseStoredNodes = storedNodes; o.RefineFineCells = fineCells;
                o.OffsetPointsChecked = pointsChecked; o.MissingPoints = missingPoints; o.MissingThinPoints = missingThin; o.MissingThinDistance = thinDistance; o.MissingDistance = missingDistance; o.MissingRefineFactor = missingFactor; o.MissingBound = missingBound; o.SurfaceComplete = surfaceComplete; o.bandWithin = within; o.OpenPatches = openPatches;
                o.PhaseMilliseconds = phases;
            }
        }

        void reset_results()
        {
            ResultStatus = Status.Failed;   // until a check below says otherwise (also if a call throws)
            Result = null; SelfIntersectionFree = false; BandCertified = false; BandDeviation = double.PositiveInfinity;
            UsedLargerCells = false; UsedSparseGrid = false; SparseStoredNodes = 0; UncertifiedTriangles = 0; UsedCellSize = 0; SuggestedCellSize = 0; RefinementLimited = false; RetriedAtSuggestedCell = false; EmptyByCubes = false; EmptyProofEvaluations = 0; OffsetPointsChecked = 0; MissingPoints = 0; MissingThinPoints = 0; MissingThinDistance = 0; MissingDistance = 0; MissingRefineFactor = 1; MissingBound = double.PositiveInfinity; SurfaceComplete = false; bandWithin = false; OpenPatches = 0; NonManifoldTriangles = 0; RefinedCells = 0; RefineFlaggedCells = 0; RefineRounds = 0; LocalRounds = 0; ReusedRounds = 0; GradedSteps = 0; RoundsForeseen = 0; RefineRejectReason = ""; RefineFineCells = 0; FinerCellUsed = false; PhaseMilliseconds = new Dictionary<string, long>();
        }

        bool compute_once()
        {
            reset_results();
            var timer = System.Diagnostics.Stopwatch.StartNew();
            Action<string> phase = (name) => { long before; PhaseMilliseconds.TryGetValue(name, out before); PhaseMilliseconds[name] = before + timer.ElapsedMilliseconds; timer.Restart(); };

            if (Mesh == null || Mesh.TriangleCount == 0)
                return fail(Status.InvalidInput, "the mesh is null or empty");
            double d = Distance;
            if (!(d != 0) || double.IsInfinity(d) || double.IsNaN(d) || !(Math.Abs(d) <= Math.Pow(2, 900)))
                return fail(Status.InvalidParameters);      // (a Distance above 2^900 was InvalidInput through the extent check, #1786)
            // (#1786: a negative depth never reached the end of the band splitting, which CertifyBand refuses; a NaN or -infinity cell
            // size fell back to RelativeCellSize silently)
            if (MaxBandSplitDepth < 0 || ExtraCertifyDepth < 0 || double.IsNaN(CellSize) || double.IsNegativeInfinity(CellSize))
                return fail(Status.InvalidParameters);
            if (!(BandTolerance >= 0 || BandTolerance < 0) || double.IsInfinity(BandTolerance))
                return fail(Status.InvalidParameters);
            if (CellSize > 0) {
                if (double.IsInfinity(CellSize) || !(CellSize <= 0.5 * Math.Abs(d)))
                    return fail(Status.InvalidParameters);
            } else if (!(RelativeCellSize > 0 && RelativeCellSize <= 0.5))
                return fail(Status.InvalidParameters);
            // the vertices of triangles only (isolated vertices are ignored)
            AxisAlignedBox3d box0 = AxisAlignedBox3d.Empty;
            foreach (int t in Mesh.TriangleIndices()) {
                Index3i tv = Mesh.GetTriangle(t);
                for (int q = 0; q < 3; ++q) {
                    Vector3d p = Mesh.GetVertex(tv[q]);
                    if (!MathUtil.IsFinite(p.x) || !MathUtil.IsFinite(p.y) || !MathUtil.IsFinite(p.z))
                        return fail(Status.InvalidInput, "a vertex coordinate is not finite");
                    box0.Contain(p);
                }
            }
            if (Mesh.IsClosed() == false)
                return fail(Status.NotClosed);
            double extent = Math.Max(box0.MaxDim, Math.Abs(d));
            if (!(extent >= Math.Pow(2, -900) && extent <= Math.Pow(2, 900)))
                return fail(Status.InvalidInput, "the extent is outside [2^-900, 2^900]");

            // the scaled copy: extent in [1, 2)
            int k = -Exponent(extent);
            double s = Pow2(k), sInv = Pow2(-k);
            DMesh3 mesh = new DMesh3(Mesh, false, MeshComponents.None);
            foreach (int v in mesh.VertexIndices().Where(v => mesh.GetVtxEdgeCount(v) == 0).ToList())
                mesh.RemoveVertex(v);   // isolated: not used (it may be far away or not finite)
            foreach (int v in mesh.VertexIndices())
                mesh.SetVertex(v, s * mesh.GetVertex(v));
            d *= s;
            double ad = Math.Abs(d);
            double h = (CellSize > 0) ? CellSize * s : RelativeCellSize * ad;
            // #1802: far from the origin the copy is also translated, by refPt, so that the grid, the Hermite points and the dual
            // contouring vertices carry the rounding of the part's size, not of its position (at UTM coordinates that rounding made
            // three collinear crease vertices non-collinear, and DualContouring kept a needle triangle). Per coordinate, only where the
            // box centre is beyond RecentreExtents extents of the part (s * extent, in [1, 2)): nearer the origin refPt is 0 and the
            // computation is the one before, bit for bit. refPt is the centre rounded to a multiple of the largest power of two at or
            // below the cell h, so every coordinate and refPt have the same sign and are within a factor 2 of each other: the
            // translation of the input is exact (Sterbenz), and the result is translated back with one rounding per coordinate
            Vector3d refPt = Vector3d.Zero;
            if (h >= Pow2(-1000)) {
                double q = Pow2(Exponent(h)), limit = (RecentreExtentsForTests > 0 ? RecentreExtentsForTests : RecentreExtents) * (s * extent);
                Vector3d c = 0.5 * (s * box0.Min) + 0.5 * (s * box0.Max);     // (halves first: no overflow near the double range)
                for (int i = 0; i < 3; ++i) {
                    double r = Math.Round(c[i] / q) * q;
                    if (Math.Abs(c[i]) > limit && MathUtil.IsFinite(r))
                        refPt[i] = r;
                }
            }
            bool recentred = refPt != Vector3d.Zero;
            if (recentred)
                foreach (int v in mesh.VertexIndices())
                    mesh.SetVertex(v, mesh.GetVertex(v) - refPt);
            double tol = (BandTolerance > 0) ? Math.Min(BandTolerance * s, double.MaxValue) : 0.5 * h;
            UsedCellSize = h * sInv;
            if (ExactMeshBoolean.IsWindingClosed(mesh)) {
                // (measured from the box centre: from the origin the terms of a thin part cancel to 0 and an inside-out one passed)
                Vector3d centre = mesh.CachedBounds.Center;
                if (MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), v => mesh.GetVertex(v) - centre).x < 0)
                    return fail(Status.InsideOut);
            } else {
                // some triangles are wound the other way: from here on the mesh wound outward. Refused as inside out only where its volume from the origin is negative
                // (the test such a mesh always had) and most of its area was turned
                DMesh3 wound = wound_outward(mesh, new DMeshAABBTree3(mesh, true));
                if (MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).x < 0 && mostly_turned(mesh, wound))
                    return fail(Status.InsideOut);
                // (the mesh as given is checked too, each piece read the way most of its area runs: the parity below makes a cavity of a shell nested in, or lying on, another of the
                // same orientation, which is refused in a consistently wound input)
                if (SkipOverlapCheckForTests == false && OverlapsItself(mesh))
                    return fail(Status.InvalidInput, OverlapRefusal);
                mesh = wound;
            }
            // #1832: the sign of the field is the ray parity of the input, which is the solid only where its winding number is 0 or 1
            // (an input that overlaps itself, or one shell nested in another of the same orientation, gets a cavity there)
            if (CancelF()) return fail(Status.Cancelled);
            if (SkipOverlapCheckForTests == false && OverlapsItself(mesh))
                return fail(Status.InvalidInput, OverlapRefusal);
            phase("inputcheck");
            if (CancelF()) return fail(Status.Cancelled);

            var tree = flat_nearest(LargerCells ? new LargeCellContour.SlabAABBTree(mesh, true) : new DMeshAABBTree3(mesh, true));
            UsedThinTriangleBounds = ThinTriangleBounds && tree.UseDirectionBoundsIfTheyPay(d);
            phase("setup");
            if (CancelF()) return fail(Status.Cancelled);

            // the grid is built again at half the cell while nothing is found and a part may still be left between the nodes (see below)
            int refinements = 0, nonManifold = 0;
            bool retry, selfFree = false, retriedAtSuggested = false;
            // the next grid runs on the sparse grid (the dense one would not fit), with at most sparseLimit stored nodes; hPrev, lastIsRetry: for a refinement that does not fit
            bool nextSparse = false, lastIsRetry = false, laterGrid = false;
            double denseOnlyAt = 0;     // the cell whose sparse grid found nothing and was not to decide: this cell again, dense
            long sparseLimit = MaxStoredNodes;
            double hPrev = h;
            DMesh3 result = null;
            // does the grid of cell hh stay within MaxGridNodes and the hard limits (the test at the top of the loop, for the retry)
            Func<double, bool> GridFits = (hh) => {
                double mg = Math.Max(d, 0) + 2 * hh;
                Vector3d o = s * box0.Min - refPt - mg * Vector3d.One - hh * GridShifts[gridAttempt];
                Vector3d fr = s * box0.Max - refPt + mg * Vector3d.One;
                double a = Math.Ceiling((fr.x - o.x) / hh) + 1, b = Math.Ceiling((fr.y - o.y) / hh) + 1, c = Math.Ceiling((fr.z - o.z) / hh) + 1;
                return a * b * c <= MaxGridNodes && a * b * c <= (1 << 28) && Math.Max(a, Math.Max(b, c)) <= int.MaxValue;
            };
            bool halvingFailed = false, halvingRefused = false;     // halvingRefused: a halving was not run for the limits (RefinementLimited, also after a retry that does not fit)
            double emptyDenseCount = 0; bool emptyUseSparse = false; long emptyStored = 0;     // the grid that found nothing, for the decision on the next one (a preferred sparse grid counts as the dense one it stands for)
            bool emptyRanSparse = false; long emptyRanStored = 0;                                  // the same grid as it ran, for the report
            // is the inset proven to leave nothing on the sparse grid of cell hh (every cell pruned, or NodesExcludeAPart on its nodes)? The proof
            // only: no mesh is taken from this grid, so whatever it cannot prove goes on as without it (#3147)
            bool proofCancelled = false, cubesTried = false;
            Func<double, long, bool> SparseProvesEmpty = (hh, storedLimit) => {
                double mg = Math.Max(d, 0) + 2 * hh;
                Vector3d o = s * box0.Min - refPt - mg * Vector3d.One - hh * GridShifts[gridAttempt];
                Vector3d fr = s * box0.Max - refPt + mg * Vector3d.One;
                double a = Math.Ceiling((fr.x - o.x) / hh) + 1, b = Math.Ceiling((fr.y - o.y) / hh) + 1, c = Math.Ceiling((fr.z - o.z) / hh) + 1;
                if (!(Math.Max(a, Math.Max(b, c)) <= SparseMaxAxis))
                    return false;
                SparseBand band = build_sparse_band(tree, d, hh, o, (int)a, (int)b, (int)c, ad + 2 * hh, storedLimit);
                phase("emptyproof");
                proofCancelled = band.Cancelled;
                // (a grid that was cancelled or is too large has no distances: it proves nothing)
                if (band.Cancelled || band.TooLarge || !NodesExcludeAPart(band.NothingKept ? 0 : band.MaxInsideU, ad, hh))
                    return false;
                UsedSparseGrid = true; SparseStoredNodes = band.Stored;
                return true;
            };
            // after a grid that found nothing and cannot be excluded as empty: another grid (true; h, retry state and nextSparse set), or the final status (false, set by fail)
            Func<bool, bool> decide = (allowHalving) => {
                // first the search on cubes: where it proves that nothing is left, no finer grid is needed for it (#3201)
                if (d < 0 && allowHalving && !cubesTried && !SkipCubeProofForTests) {
                    cubesTried = true;
                    bool empty = no_point_deeper_than(tree, mesh.CachedBounds, ad, CancelF, (long)Math.Min(EmptyProofMaxEvaluations, 2 * emptyDenseCount), UseParallel, ref EmptyProofEvaluations);
                    phase("emptycubes");
                    if (CancelF()) { fail(Status.Cancelled); return false; }
                    if (empty) {
                        EmptyByCubes = true;
                        fail(Status.Empty);
                        return false;
                    }
                }
                // the next grid: dense where it fits the limits, else the sparse grid (stored nodes about 4 times as many per halving) within the refinement limits
                bool denseNextFits = emptyDenseCount * 8 <= MaxGridNodes && emptyDenseCount * 8 <= (1 << 28) && emptyDenseCount * 8 <= MaxRefinementNodes;
                long halvingLimit = Math.Min(MaxStoredNodes, MaxRefinementNodes);
                bool withinLimits = denseNextFits || !(emptyUseSparse && emptyStored * 2 > halvingLimit);
                // master's order (bit for bit): a dense halving where it fits, else the dense retry where that runs; the sparse halving only where master ends NotResolved
                bool masterRetry = RetryAtSuggestedCell && !retriedAtSuggested && GridFits(0.25 * h);
                if (allowHalving && refinements < MaxCellRefinements && !withinLimits) halvingRefused = true;
                if (allowHalving && refinements < MaxCellRefinements && (denseNextFits || (withinLimits && !masterRetry))) {
                    ++refinements;
                    hPrev = h; lastIsRetry = false; laterGrid = true;
                    nextSparse = !denseNextFits; sparseLimit = halvingLimit;
                    h *= 0.5;
                    UsedCellSize = h * sInv;
                    if (CancelF()) { fail(Status.Cancelled); return false; }
                    return true;
                }
                // where the retry runs instead of a sparse halving, that halving is tried for an emptiness proof alone: a quarter of the retry's
                // nodes, and the meshes stay those of the retry
                if (allowHalving && refinements < MaxCellRefinements && withinLimits && !denseNextFits && masterRetry && d < 0) {
                    if (SparseProvesEmpty(0.5 * h, halvingLimit)) {
                        ++refinements;
                        UsedCellSize = 0.5 * h * sInv;
                        fail(Status.Empty);
                        return false;
                    }
                    if (proofCancelled || CancelF()) { fail(Status.Cancelled); return false; }
                }
                bool retryDense = GridFits(0.25 * h);
                if (RetryAtSuggestedCell && !retriedAtSuggested && (retryDense || !(emptyUseSparse && emptyStored * 4 > MaxStoredNodes))) {
                    // one grid at the suggested cell (a quarter of this one): the halvings are over or were limited, this step is bounded by MaxGridNodes (MaxStoredNodes on the sparse grid) alone
                    retriedAtSuggested = true; RetriedAtSuggestedCell = true; halvingFailed = false;   // (the verdict of the retry grid is not "limited")
                    refinements = MaxCellRefinements;   // no more halvings from here
                    hPrev = h; lastIsRetry = true; laterGrid = true;
                    nextSparse = false; sparseLimit = MaxStoredNodes;      // (a grid over MaxGridNodes is the sparse grid by itself)
                    h *= 0.25;
                    UsedCellSize = h * sInv;
                    if (CancelF()) { fail(Status.Cancelled); return false; }
                    return true;
                }
                RefinementLimited = halvingFailed || (refinements < MaxCellRefinements && !withinLimits);
                SuggestedCellSize = 0.25 * h * sInv;
                fail(Status.NotResolved);
                return false;
            };
            // a halving or the retry whose sparse grid does not fit: the limits of the dense path (the cell before it is reported; a failed halving goes on to the retry)
            Func<bool> laterTooLarge = () => {
                h = hPrev; UsedCellSize = h * sInv;
                UsedSparseGrid = emptyRanSparse; SparseStoredNodes = emptyRanStored;      // (the grid that was built last is the one before)
                if (lastIsRetry) {
                    RetriedAtSuggestedCell = false; RefinementLimited = halvingRefused;
                    SuggestedCellSize = 0.25 * h * sInv;
                    fail(Status.NotResolved);
                    return false;
                }
                halvingFailed = true; halvingRefused = true;
                return decide(false);
            };
            DualContouring dcLast = null; Func<double, Func<Vector3i, double>, int, List<Vector3i>, DualContouring> contourLast = null; List<Vector3i> cellsLast = null; Func<Vector3i, double> nodeValueLast = null; Vector3d originLast = default(Vector3d); double hLast = 0;
            do {
                retry = false;
                dcLast = null;
                // the grid: the box of the input, the offset and two cells, shifted by an odd fraction of a cell
                AxisAlignedBox3d box = new AxisAlignedBox3d(s * box0.Min - refPt, s * box0.Max - refPt);   // exact: a power of two, and Sterbenz (refPt)
                double margin = Math.Max(d, 0) + 2 * h;
                Vector3d origin = box.Min - margin * Vector3d.One - h * GridShifts[gridAttempt];
                Vector3d far = box.Max + margin * Vector3d.One;
                double nxd = Math.Ceiling((far.x - origin.x) / h) + 1, nyd = Math.Ceiling((far.y - origin.y) / h) + 1, nzd = Math.Ceiling((far.z - origin.z) / h) + 1;
                if (LargerCells && !laterGrid) {
                    var untouched = new Snapshot(this);
                    if (attempt_larger(mesh, tree as LargeCellContour.SlabAABBTree, d, h, origin, nxd, nyd, nzd, refPt, recentred, s * extent, sInv, phase))
                        return ResultStatus == Status.Success;
                    // (nothing of the attempt stays but its time)
                    Dictionary<string, long> times = PhaseMilliseconds;
                    untouched.Restore(this);
                    PhaseMilliseconds = times;
                    if (CancelF()) return fail(Status.Cancelled);
                }
                // the dense grid where it fits; else the sparse grid (stored nodes within MaxGridNodes, MeshOffsetSparse.cs)
                bool denseFits = nxd * nyd * nzd <= MaxGridNodes && nxd * nyd * nzd <= (1 << 28) && Math.Max(nxd, Math.Max(nyd, nzd)) <= int.MaxValue;
                bool useSparse = !denseFits || ForceSparseForTests || nextSparse;
                // a large grid (the retry grid of 64 times the nodes always) runs on the sparse grid also where the dense one fits: the same mesh, and the distances
                // and signs of the nodes away from the offset are not computed (#3113, #3201); dense where the band is too large, and where nothing is found and the
                // sparse grid excludes a part: it can prove more than the nodes of the dense grid, whose verdict (Empty or not resolved) stays
                bool preferSparse = !useSparse && h != denseOnlyAt && (lastIsRetry || nxd * nyd * nzd > PreferSparseNodes) && Math.Max(nxd, Math.Max(nyd, nzd)) <= SparseMaxAxis;
                useSparse |= preferSparse;
                double denseCount = nxd * nyd * nzd;
                UsedSparseGrid = useSparse; SparseStoredNodes = 0;
                if (useSparse && !(Math.Max(nxd, Math.Max(nyd, nzd)) <= SparseMaxAxis))
                    { if (!laterGrid) return fail(Status.GridTooLarge); if (laterTooLarge()) { retry = true; continue; } return false; }
                int nx = (int)nxd, ny = (int)nyd, nz = (int)nzd;
                long nodeCount = useSparse ? 0 : (long)nx * ny * nz;
                long limitForThisGrid = sparseLimit;
                Func<int, int, int, long> idx = (i, j, l) => i + (long)nx * (j + (long)ny * l);
                Func<int, int, int, Vector3d> nodePos = (i, j, l) => new Vector3d(origin.x + h * i, origin.y + h * j, origin.z + h * l);

                double cap = ad + 2 * h;
                double maxU = 0;
                List<Vector3i> cells;
                Func<Vector3i, double> nodeValue;
                SparseBand band = null;
                if (useSparse) {
                    band = build_sparse_band(tree, d, h, origin, nx, ny, nz, cap, limitForThisGrid);
                    if (band.Cancelled || CancelF()) return fail(Status.Cancelled);
                    if (band.TooLarge && preferSparse) {
                        band = null; useSparse = false; UsedSparseGrid = false;
                        nodeCount = (long)nx * ny * nz;
                    }
                }
                if (useSparse) {
                    if (band.TooLarge) { if (!laterGrid) return fail(Status.GridTooLarge); if (laterTooLarge()) { retry = true; continue; } return false; }
                    SparseStoredNodes = band.Stored;
                    cells = band.Cells; nodeValue = band.Value; maxU = band.NothingKept ? 0 : band.MaxInsideU;      // every cell pruned: nothing is left (0 satisfies the bound below); an Empty proof from the stored nodes holds for |d| > 0.8661 h only, at least as strong as the dense proof (MaxInsideU is a maximum over a subset of the dense nodes)
                    phase("sparse");
                } else {
                // unsigned distance at the nodes, up to |d| + 2h (farther nodes keep that value: only their sign matters)
                double[] u = new double[nodeCount];
                Action<int> slice = (l) => {
                    for (int j = 0; j < ny; ++j)
                        for (int i = 0; i < nx; ++i) {
                            double dsq;
                            int t = tree.FindNearestTriangle(nodePos(i, j, l), out dsq, cap);
                            u[idx(i, j, l)] = (t == DMesh3.InvalidID) ? cap : Math.Min(Math.Sqrt(dsq), cap);
                        }
                };
                if (UseParallel) gParallel.ForEach(Interval1i.Range(nz), slice);
                else for (int l = 0; l < nz; ++l) slice(l);
                phase("distance");
                if (CancelF()) return fail(Status.Cancelled);

                // signs: a node farther than 1.5 h from the input shares the side of the input with its neighbours (the grid edge to
                // them stays off the input), so one exact inside test per connected set of such nodes; nodes within 1.5 h < |d| of
                // the input do not need a sign (F = d - sd has the sign of d for any sign of sd there)
                sbyte[] side = new sbyte[nodeCount];
                double reach = 1.5 * h;
                var queue = new Queue<long>();
                for (long n0 = 0; n0 < nodeCount; ++n0) {
                    if (side[n0] != 0 || !(u[n0] > reach)) continue;
                    int i0 = (int)(n0 % nx), j0 = (int)((n0 / nx) % ny), l0 = (int)(n0 / ((long)nx * ny));
                    side[n0] = tree.IsInside(nodePos(i0, j0, l0)) ? (sbyte)-1 : (sbyte)1;
                    queue.Enqueue(n0);
                    while (queue.Count > 0) {
                        long n = queue.Dequeue();
                        int i = (int)(n % nx), j = (int)((n / nx) % ny), l = (int)(n / ((long)nx * ny));
                        for (int q = 0; q < 6; ++q) {
                            int a = i + (q == 0 ? 1 : q == 1 ? -1 : 0), b = j + (q == 2 ? 1 : q == 3 ? -1 : 0), c = l + (q == 4 ? 1 : q == 5 ? -1 : 0);
                            if (a < 0 || b < 0 || c < 0 || a >= nx || b >= ny || c >= nz) continue;
                            long m = idx(a, b, c);
                            if (side[m] != 0) continue;
                            side[m] = side[n];
                            if (u[m] > reach) queue.Enqueue(m);
                        }
                    }
                }
                // F = d - sd, inside (of the offset solid) where F > 0
                double[] f = new double[nodeCount];
                for (long n = 0; n < nodeCount; ++n)
                    f[n] = d - (side[n] < 0 ? -u[n] : u[n]);
                // the largest distance from the input among the nodes that may be inside it (those not known to be outside): the part left by an
                // inset exists only if some node is within sqrt(3) / 2 h of it (u is 1-Lipschitz, and the ball of radius |d| around a point of it is
                // inside the input), so below ad - 0.8661 h nothing can be left between the nodes
                for (long n = 0; n < nodeCount; ++n)
                    if (side[n] <= 0 && u[n] > maxU) maxU = u[n];
                u = null; side = null;
                phase("signs");
                if (CancelF()) return fail(Status.Cancelled);

                // candidate cells: a sign change among the corners
                cells = new List<Vector3i>();
                for (int l = 0; l + 1 < nz; ++l)
                    for (int j = 0; j + 1 < ny; ++j)
                        for (int i = 0; i + 1 < nx; ++i) {
                            bool any = false, all = true;
                            for (int q = 0; q < 8; ++q) {
                                bool ins = f[idx(i + (q & 1), j + ((q >> 1) & 1), l + ((q >> 2) & 1))] > 0;
                                any |= ins; all &= ins;
                            }
                            if (any && !all) cells.Add(new Vector3i(i, j, l));
                        }
                phase("cells");

                nodeValue = (Vector3i n) => (n.x < 0 || n.y < 0 || n.z < 0 || n.x >= nx || n.y >= ny || n.z >= nz) ? -cap : f[idx(n.x, n.y, n.z)];
                }

                DMesh3 resultOfRound = null;
                if (KeepFieldForTests) { FieldCellsForTests = cells; FieldValueForTests = nodeValue; FieldDimsForTests = new Vector3i(nx, ny, nz); }
                if (cells.Count > 0) {
                    Func<double, Func<Vector3i, double>, int, List<Vector3i>, DualContouring> contourOf = contour_on_grid(tree, d, cap, origin, h, nx, ny, nz);
                    DualContouring dc = contourOf(h, nodeValue, 1, cells);
                    if (!dc.IndicesFit())      // (a dense grid over 2^21 nodes along an axis, with a raised MaxGridNodes; SparseMaxAxis keeps the sparse grid below)
                        { if (!laterGrid) return fail(Status.GridTooLarge); if (laterTooLarge()) { retry = true; continue; } return false; }
                    dc.Generate();
                    phase("contour");
                    if (CancelF()) return fail(Status.Cancelled);
                    dcLast = dc; cellsLast = cells; nodeValueLast = nodeValue; originLast = origin; hLast = h; contourLast = contourOf;
                    resultOfRound = dc.Mesh;
                    nonManifold = dc.NonManifoldTriangles; selfFree = dc.SelfIntersectionFree;
                    dc.ReleaseWork();      // (dc stays for the rounds on the whole grid)
                }
                result = resultOfRound;
                if (cells.Count == 0 || result == null || result.TriangleCount == 0) {
                    // nothing at this grid: provably nothing if the inset is deeper than the nodes can see, otherwise a part thinner than the grid
                    // may be left between the nodes (#1597): refine, or report that it is not resolved
                    // (what a preferred sparse grid cannot exclude, the dense grid cannot either: the nodes of the one are some of the other's)
                    if (preferSparse && useSparse && d < 0 && NodesExcludeAPart(maxU, ad, h)) { denseOnlyAt = h; retry = true; continue; }
                    if (!(d < 0 && !NodesExcludeAPart(maxU, ad, h)))
                        return fail(Status.Empty);
                    emptyDenseCount = denseCount; emptyUseSparse = useSparse && !preferSparse; emptyStored = emptyUseSparse ? SparseStoredNodes : 0;
                    emptyRanSparse = useSparse; emptyRanStored = SparseStoredNodes;
                    if (decide(true)) { retry = true; continue; }
                    return false;
                }
                NonManifoldTriangles = nonManifold;
                SelfIntersectionFree = selfFree;
            } while (retry);
            tol = (BandTolerance > 0) ? Math.Min(BandTolerance * s, double.MaxValue) : 0.5 * h;

            // the band certificate, on the scaled copy
            int unc;
            var badTriangles = (RefineUncertified && !suppressRefine) ? new List<int>() : null;
            bool parts = RepairsMissing || badTriangles != null;      // (a part of the contour may be made again)
            var coarseBad = parts ? badTriangles ?? new List<int>() : null;
            double[] coarseDev = parts ? new double[result.MaxTriangleID] : null;
            double dev = band_deviation(mesh, tree, result, d, tol, MaxBandSplitDepth, UseParallel, out unc, coarseBad,
                ExtraCertifyDepth, CancelF, coarseDev);
            if (CancelF()) return fail(Status.Cancelled);
            LocalBase localBase = parts && dcLast != null ? new LocalBase { Coarse = result, CoarseBad = coarseBad, CoarseDev = coarseDev, CoarseFree = SelfIntersectionFree, Cells = cellsLast, Contour = (part) => contourLast(hLast, nodeValueLast, 1, part) } : null;
            phase("band");
            List<Vector3i> region = null;
            if (badTriangles != null && unc > 0 && dev > tol && dcLast != null && NonManifoldTriangles == 0 && !CancelF()) {
                // up to three rounds: half the cell around the uncertified triangles, then a quarter and an eighth of it around those still uncertified (and the cells of the earlier rounds)
                for (int round = 0; round < 3 && unc > 0 && dev > tol && badTriangles.Count > 0 && !CancelF(); ++round) {
                    var nextBad = new List<int>();
                    DMesh3 refined = refine_uncertified(dcLast, localBase, cellsLast, nodeValueLast, originLast, hLast, tree, mesh, result, badTriangles, d, tol, selfFree,
                        2 << round, ref region, ref dev, ref unc, nextBad);
                    if (refined == null) break;
                    result = refined; selfFree = SelfIntersectionFree; badTriangles = nextBad; RefineRounds = round + 1;
                }
                phase("refine");
            }
            if (CancelF()) return fail(Status.Cancelled);

            double wayBack = 0;
            if (recentred) {
                // back to the input's position: one rounding per coordinate, at most half an ulp of the returned coordinate. A
                // returned coordinate is within |refPt| + 3.25 e of the origin on a recentred axis (e = s * extent: the half box,
                // the offset and the grid's margin of 3 cells, the rounding of refPt), m below can be smaller by up to 1.25 e, but
                // |refPt| > 16 e, so its exponent is at most one less: a whole ulp of m covers the half ulp (and the roundings of
                // Math.Sqrt(3) and of the sum). sqrt(3) of it bounds the move of a vertex, so of every point of a triangle, and sd
                // is 1-Lipschitz: the band certificate of the copy holds for the returned mesh with this term, and so does the bound of the missing surface
                double m = Math.Max(Math.Abs(refPt.x), Math.Max(Math.Abs(refPt.y), Math.Abs(refPt.z))) + 2 * (s * extent) + ad;
                wayBack = Math.Sqrt(3) * Pow2(Exponent(m) - 52);
            }
            // (the result before the repair of missing surface)
            DMesh3 before = result; double beforeDev = dev; int beforeUnc = unc; bool beforeFree = SelfIntersectionFree; Cover beforeCover = null; List<Vector3i> regionBefore = region;
            if (CheckMissingSurface) {
                double near = Math.Max(0.5 * tol, tol - wayBack);
                Cover cover = cover_offset(mesh, tree, result, d, h, near, UseParallel, CancelF);
                if (CancelF()) return fail(Status.Cancelled);
                phase("missing");
                beforeCover = cover;
                bool repairing = false; missingRefineCells = 0; missingWork = new_missing_work();
                if (RepairsMissing && !suppressRefine && !suppressMissing && dcLast != null && NonManifoldTriangles == 0) {
                    repairing = cover.Bound > near;
                    try {
                        RepairForTests?.Invoke();
                        repair_missing(dcLast, localBase, nodeValueLast, originLast, hLast, contourLast, tree, mesh, d, h, tol, near, ref result, ref cover, ref region, ref dev, ref unc);
                    } catch (Exception e) when (OutOfMemory(e)) {
                        // (the result without the repair is there; one of its steps may have changed the outputs)
                        result = before; cover = beforeCover; region = regionBefore; dev = beforeDev; unc = beforeUnc;
                        SelfIntersectionFree = beforeFree; MissingRefineFactor = 1; GradedSteps = 0; RefineRejectReason = "out of memory";
                    }
                    phase("refinemissing");
                }
                if (repairing && CancelF()) RefineRejectReason = Cut;       // (the result of the last round that was kept)
                set_cover(cover, cover.Thin, result, h, wayBack, tol, sInv);
            }

            bool ok = way_back(result, dev, unc, wayBack, tol, refPt, sInv, recentred, phase);
            if (wayBackBroke && MissingRefineFactor > 1 && GradedSteps > 0 && !CancelF()) {
                // (broken with the finer cells of the steps: the rounds that cut everything again have other triangles, so they are tried on this grid before another one)
                var steps = new Snapshot(this);
                DMesh3 result2 = before; double dev2 = beforeDev; int unc2 = beforeUnc; Cover cover2 = beforeCover; List<Vector3i> region2 = regionBefore;
                double near = Math.Max(0.5 * tol, tol - wayBack);
                SelfIntersectionFree = beforeFree; MissingRefineFactor = 1; RefineRejectReason = ""; missingRefineCells = 0; missingWork = new_missing_work(); localBase.Misfit.Clear();
                suppressSteps = true;
                repair_missing(dcLast, localBase, nodeValueLast, originLast, hLast, contourLast, tree, mesh, d, h, tol, near, ref result2, ref cover2, ref region2, ref dev2, ref unc2);
                suppressSteps = false;
                phase("refinemissing");
                if (MissingRefineFactor > 1) {
                    if (CancelF()) RefineRejectReason = Cut;
                    set_cover(cover2, cover2.Thin, result2, h, wayBack, tol, sInv);
                    wayBackBroke = false;
                    ok = way_back(result2, dev2, unc2, wayBack, tol, refPt, sInv, recentred, phase);
                } else
                    steps.Restore(this);
            }
            if (wayBackBroke && MissingRefineFactor > 1) {
                // (broken with the finer cells: the result without them, for compute_attempts)
                var with = new Snapshot(this);
                SelfIntersectionFree = beforeFree; MissingRefineFactor = 1; RefineRejectReason = "";
                set_cover(beforeCover, beforeCover.Thin, before, h, wayBack, tol, sInv);
                way_back(before, beforeDev, beforeUnc, wayBack, tol, refPt, sInv, recentred, phase);
                unrepaired = new Snapshot(this);
                with.Restore(this);
                wayBackBroke = true;
            }
            return ok;
        }

        // makes the contour of cells of this grid (or of one with per cells of it to one of the grid along each axis)
        Func<double, Func<Vector3i, double>, int, List<Vector3i>, DualContouring> contour_on_grid(DMeshAABBTree3 tree, double d, double cap, Vector3d gridOrigin, double gridH, int gx, int gy, int gz)
        {
            // the side of the input along a sign-changing grid edge: every point of it is within h < |d| / 2 of a node whose
            // field is beyond the offset, so the edge stays off the input: outside it for an offset, inside for an inset
            double edgeSide = d > 0 ? 1 : -1;
            return (cellSize, values, per, contourCells) => {
                var c = new DualContouring() {
                    Implicit = new FieldImplicit() { Owner = this, Tree = tree, D = d },
                    IsoValue = 0, CellSize = cellSize, CancelF = CancelF, ParallelCompute = UseParallel,
                    QEFEigenTolerance = DualContouring.LegacyQEFEigenTolerance,   // pinned: the default changed with ExactHermite, this caller has its own HermiteF
                    Simplify = false,   // pinned: uniform output
                    // the threshold of NotCleanReason (area below 1e-12 of the squared diagonal of the RESULT's box) taken for the box of the GRID: every vertex of the
                    // contour lies in the grid, so the result's box is inside it, its diagonal is at most the grid's and this floor is at least NotCleanReason's own
                    // threshold on the result (a triangle that NotCleanReason calls degenerate is below the floor: as strict, or stricter). A quad split with a triangle
                    // below it loses against one without (#2211)
                    AreaFloor = UseAreaFloor ? AreaFloorFor(Math.Pow(gx * gridH, 2) + Math.Pow(gy * gridH, 2) + Math.Pow(gz * gridH, 2)) : 0,
                    Bounds = new AxisAlignedBox3d(gridOrigin, gridOrigin + new Vector3d((gx - 1) * gridH, (gy - 1) * gridH, (gz - 1) * gridH)),
                    CandidateCells = contourCells,
                    NodeValueF = values,
                    NodeValuesAreStored = true
                };
                c.HermiteF = (Vector3d a, Vector3d b, Vector3d p, out Vector3d point, out Vector3d normal) =>
                    hermite(tree, d, edgeSide, cap, a, b, double.NaN, double.NaN, out point, out normal);
                c.HermiteValuesF = (Vector3d a, Vector3d b, double fa, double fb, out Vector3d point, out Vector3d normal) =>
                    hermite(tree, d, edgeSide, cap, a, b, fa, fb, out point, out normal);
                return c;
            };
        }

        // the rounds with finer cells around what the check found missing, and the tips after them
        void repair_missing(DualContouring dc, LocalBase local, Func<Vector3i, double> nodeValue, Vector3d origin, double hGrid, Func<double, Func<Vector3i, double>, int, List<Vector3i>, DualContouring> contour,
            DMeshAABBTree3 tree, DMesh3 mesh, double d, double h, double tol, double near, ref DMesh3 result, ref Cover cover, ref List<Vector3i> region, ref double dev, ref int unc, bool owed = false)
        {
            // owed: cover is that of the result before cells became small (LargerCells): a round that is kept checks what changed, else it is checked here
            string reasonBefore = RefineRejectReason;
            if (at_limit(reasonBefore)) RefineRejectReason = "";      // (that of RefineUncertified: it does not end this repair)
            int from = Math.Max(2, 1 << RefineRounds);
            if (GradedRounds && !suppressSteps && !largerPath && !owed && local != null && LocalRefinement) {
                bool done = repair_graded(dc, local, nodeValue, origin, hGrid, contour, tree, mesh, d, h, tol, near, ref result, ref cover, ref region, ref dev, ref unc);
                if (done) {
                    if (RefineRejectReason == "" && at_limit(reasonBefore)) RefineRejectReason = reasonBefore;
                    return;
                }
                RefineRejectReason = "";
                from = Math.Max(from, MissingRefineFactor);
            }
            var badCells = new List<Vector3i>();
            var again = new RejectedCells(cell_at(mesh.CachedBounds.Max + Math.Abs(d) * Vector3d.One, origin, hGrid));
            MissingRound last = null;        // (the round before)
            MissingRound finest = null;      // (the round at the finest cells, if it is kept)
            for (int F = from; F <= FinestRound && cover.Bound > near && !CancelF(); F *= 2) {
                List<Vector3i> region2 = region; double dev2 = dev; int unc2 = unc;
                Func<Vector3d, bool> nearby = null; bool free2 = SelfIntersectionFree;
                var round = new MissingRound();
                DMesh3 refined = refine_missing(dc, local, nodeValue, origin, hGrid, tree, mesh, result, cover.Missing.Concat(cover.Open).ToList(), badCells, d, tol, F, ref region2, ref dev2, ref unc2, ref free2, out nearby, round, last);
                last = round;
                if (refined == null) {
                    if (owed) { cover = local.Owed(result, null); owed = false; local.Unchecked = local.SinceResult; }
                    if (at_limit(RefineRejectReason)) break;
                    // (a few triangles, mostly at the border of the finer cells, are not certified: the same round once more with their cells among the finer ones)
                    if (RefineRejectReason == "bound not lower" && again.Add(badCells, F, rejectedUnc, rejectedDev)) F /= 2;
                    continue;
                }
                if (largerPath) LargerRoundForTests?.Invoke(result, refined, nearby);
                Cover left = cover_again(mesh, tree, refined, d, h, near, nearby);
                if (owed || (local != null && local.Unchecked)) left.Add(local.Owed(refined, nearby));
                if (CancelF()) break;
                if (!left.BetterThan(cover, h)) {
                    if (owed) { cover = local.Owed(result, null); owed = false; local.Unchecked = local.SinceResult; }
                    RefineRejectReason = "not less missing"; continue;
                }
                owed = false; if (local != null) local.Unchecked = false;
                left.AddThin(cover);
                result = refined; cover = left; region = region2; dev = dev2; unc = unc2;
                SelfIntersectionFree = free2; MissingRefineFactor = F; RefineRejectReason = ""; if (F == FinestRound) finest = round;
            }
            if (cover.Bound > near && !at_limit(RefineRejectReason) && !CancelF())
                refine_tips(dc, local, finest, nodeValue, origin, hGrid, contour, tree, mesh, d, tol, near, ref result, ref cover, region, ref dev, ref unc);
            if (RefineRejectReason == "" && at_limit(reasonBefore)) RefineRejectReason = reasonBefore;
        }

        // thin: the points of thin parts that the first result misses; result: still in the frame of the grid
        void set_cover(Cover cover, List<ThinPatch> thin, DMesh3 result, double h, double wayBack, double tol, double sInv)
        {
            OffsetPointsChecked = (int)Math.Min(int.MaxValue, cover.Patches); MissingPoints = cover.Missing.Count; MissingDistance = cover.Largest * sInv;
            double thinAway, bound = cover.Bound;
            MissingThinPoints = thin_missing(thin, result, Math.Max(0.5 * tol, tol - wayBack), h, out thinAway, ref bound);
            MissingThinDistance = thinAway * sInv; MissingBound = (bound + wayBack) * sInv; SurfaceComplete = bound + wayBack <= tol; OpenPatches = cover.Open.Count;
        }

        // the result back in the input's frame, with what is decided there: SelfIntersectionFree, the band certificate and the status
        bool way_back(DMesh3 result, double dev, int unc, double wayBack, double tol, Vector3d refPt, double sInv, bool recentred, Action<string> phase)
        {
            if (recentred) {
                dev += wayBack;
                foreach (int v in result.VertexIndices())
                    result.SetVertex(v, result.GetVertex(v) + refPt);
            }
            foreach (int v in result.VertexIndices())
                result.SetVertex(v, sInv * result.GetVertex(v));
            if (recentred && SelfIntersectionFree) {
                SelfIntersectionFree = !MeshRepairMetrics.HasSelfIntersections(result);   // decided again on the returned coordinates
                wayBackBroke = !SelfIntersectionFree;
                phase("selfcheck");
            }
            if (SelfIntersectionFree && MeshRobustRepair.HasDegenerateTriangles(result)) {
                // a triangle that NotCleanReason calls degenerate is left (both splits of a quad had one, or it is not from a quad): not a clean solid. Another
                // grid shift may avoid it (as for the way back above); else the first attempt's result is returned with the flag false (#2211)
                SelfIntersectionFree = false;
                wayBackBroke = true;
            }
            Result = result;
            BandDeviation = dev * sInv;
            UncertifiedTriangles = unc;
            bandWithin = dev <= tol;
            BandCertified = bandWithin && SurfaceComplete && SelfIntersectionFree;     // (a mesh that crosses itself bounds no solid, so it is no certified offset)
            bool finite = result.VertexIndices().All(v => {
                Vector3d p = result.GetVertex(v);
                return MathUtil.IsFinite(p.x) && MathUtil.IsFinite(p.y) && MathUtil.IsFinite(p.z);
            });
            ResultStatus = (NonManifoldTriangles == 0 && finite && result.IsClosed() && !result.VertexIndices().Any(v => result.IsBowtieVertex(v))) ? Status.Success : Status.Failed;
            return ResultStatus == Status.Success;
        }


        // (#2623) One refinement of the cells around the uncertified triangles (and the cells of an earlier round, region) at the factor F (2, 4 or 8) of the cell,
        // kept only where the band bound is lower (RefineUncertified). The fields RefinedCells, RefineFlaggedCells, NonManifoldTriangles and SelfIntersectionFree
        // describe the returned mesh; null: the first result stays. region and bad: the refined cells and the uncertified triangles of the returned mesh
        DMesh3 refine_uncertified(DualContouring dc, LocalBase local, List<Vector3i> cells, Func<Vector3i, double> nodeValue, Vector3d origin, double h, DMeshAABBTree3 tree,
            DMesh3 input, DMesh3 first, List<int> bad, double d, double tol, bool firstSelfFree, int F, ref List<Vector3i> priorRegion, ref double dev, ref int unc, List<int> newBad)
        {
            var candidate = new HashSet<long>(EdgeKeyComparer.Instance);
            foreach (Vector3i c in cells) candidate.Add(pack(c.x, c.y, c.z));
            // the cells of the vertices of the uncertified triangles and their neighbours (a vertex lies in its cell, up to the rounding of the division)
            var regionKeys = new HashSet<long>(EdgeKeyComparer.Instance);
            var region = new List<Vector3i>();
            if (priorRegion != null)
                foreach (Vector3i c in priorRegion) if (regionKeys.Add(pack(c.x, c.y, c.z))) region.Add(c);
            foreach (int tid in bad) {
                Index3i t = first.GetTriangle(tid);
                for (int k = 0; k < 3; ++k) {
                    Vector3d v = first.GetVertex(t[k]);
                    int ci = (int)Math.Floor((v.x - origin.x) / h), cj = (int)Math.Floor((v.y - origin.y) / h), cl = (int)Math.Floor((v.z - origin.z) / h);
                    for (int dl = -1; dl <= 1; ++dl)
                        for (int dj = -1; dj <= 1; ++dj)
                            for (int di = -1; di <= 1; ++di) {
                                int i = ci + di, j = cj + dj, l = cl + dl;
                                if (i < 0 || j < 0 || l < 0) continue;
                                long key = pack(i, j, l);
                                if (candidate.Contains(key) && regionKeys.Add(key)) region.Add(new Vector3i(i, j, l));
                            }
                }
            }
            region.Sort((a, b) => a.z != b.z ? a.z.CompareTo(b.z) : (a.y != b.y ? a.y.CompareTo(b.y) : a.x.CompareTo(b.x)));      // a fixed order
            RefineFlaggedCells = region.Count;
            if (region.Count == 0) return null;
            Func<Vector3i, double> fine = fine_node_value(tree, nodeValue, origin, h, d, F);
            var found = new List<Vector3i>[region.Count];
            long most = MaxFineCells, all = 0;      // (once there are more the round is rejected, whichever cells were first)
            Action<int> cross = (i) => {
                if (System.Threading.Interlocked.Read(ref all) > most) return;
                Vector3i c = region[i];
                long count = 0;
                found[i] = new List<Vector3i>();
                crossed_fine_cells(tree, fine, origin, h, Math.Abs(d), new Vector3i(F * c.x, F * c.y, F * c.z), F, F, found[i], ref count);
                found[i].Sort((x, y) => x.z != y.z ? x.z.CompareTo(y.z) : (x.y != y.y ? x.y.CompareTo(y.y) : x.x.CompareTo(y.x)));
                System.Threading.Interlocked.Add(ref all, found[i].Count);
            };
            if (UseParallel) gParallel.ForEach(Interval1i.Range(region.Count), cross);
            else for (int i = 0; i < region.Count; ++i) cross(i);
            if (all > most) { if (!CancelF()) RefineRejectReason = "node limit"; return null; }
            var fineCells = new List<Vector3i>();
            foreach (List<Vector3i> l in found) fineCells.AddRange(l);
            RefineFineCells = fineCells.Count;
            if (CancelF()) return null;
            int unc2 = 0;
            double dev2 = 0;
            RefineRejectReason = "";
            if (local != null && ExtraCertifyDepth == 0) {      // (what the extra levels pass depends on how many triangles fail in all, the kept ones that passed only by them too)
                // only the cells around the region are contoured and certified again: the same triangles, in another order
                var round = new MissingRound { F = F };
                Func<Vector3d, bool> nearby;
                DMesh3 joined = refine_local(local, origin, h, tree, input, first, region, region, fineCells, fine, d, tol, F, ref dev2, ref unc2, new List<Vector3d>(), out nearby, round, asWhole: true);
                if (CancelF()) return null;
                if (joined != null) {
                    if (!(dev2 < dev || (dev2 == dev && unc2 < unc))) { RefineRejectReason = "bound not lower"; return null; }
                    newBad.AddRange(round.Bad);
                    dev = dev2; unc = unc2;
                    priorRegion = region; RefinedCells = region.Count; NonManifoldTriangles = 0; SelfIntersectionFree = true;
                    return joined;
                }
                if (RefineRejectReason != "") return null;      // (the contour of the whole grid has the same flat triangle)
            }
            dc.SetRefinement(F, region, fineCells, fine);
            if (!dc.IndicesFit()) { RefineRejectReason = "node limit"; return null; }
            dc.Generate();
            DMesh3 second = dc.Mesh;
            if (CancelF()) return null;
            if (second == null) { RefineRejectReason = "not closed or non-manifold"; return null; }
            string reject = refined_reject_reason(dc, first, second, firstSelfFree);
            if (reject != "") { RefineRejectReason = reject; return null; }
            dev2 = band_deviation(input, tree, second, d, tol, MaxBandSplitDepth, UseParallel, out unc2, newBad,
                ExtraCertifyDepth, CancelF);
            if (CancelF()) return null;
            if (!(dev2 < dev || (dev2 == dev && unc2 < unc))) { RefineRejectReason = "bound not lower"; return null; }
            dev = dev2; unc = unc2;
            RefineRejectReason = ""; priorRegion = region; RefinedCells = region.Count; NonManifoldTriangles = 0; SelfIntersectionFree = dc.SelfIntersectionFree;
            return second;
        }

        static int log2(int F) { int n = 0; while ((1 << n) < F) ++n; return n; }

        static Func<Vector3i, double> fine_node_value(DMeshAABBTree3 tree, Func<Vector3i, double> nodeValue, Vector3d origin, double h, double d, int F)
        {
            // the field at a fine node: that of the coarse grid at its own nodes, else the formula of the dense path (a node within 1.5 fine cells of the input needs
            // no side: F = d - sd has the sign of d for either, as |d| > 1.5 h)
            int log2F = log2(F);
            double ad = Math.Abs(d), hf = h / F, cap = ad + 2 * h, reach = 1.5 * hf;
            var cache = new System.Collections.Concurrent.ConcurrentDictionary<long, double>(EdgeKeyComparer.Instance);
            return (Vector3i n) => {
                if (((n.x | n.y | n.z) & (F - 1)) == 0) return nodeValue(new Vector3i(n.x >> log2F, n.y >> log2F, n.z >> log2F));
                long key = pack(n.x + (1 << 19), n.y + (1 << 19), n.z + (1 << 19));
                double val;
                bool cached = n.x >= -(1 << 19) && n.y >= -(1 << 19) && n.z >= -(1 << 19) && n.x < (1 << 20) && n.y < (1 << 20) && n.z < (1 << 20);
                if (cached && cache.TryGetValue(key, out val)) return val;
                var q = new Vector3d(origin.x + hf * n.x, origin.y + hf * n.y, origin.z + hf * n.z);
                double dsq;
                int t = tree.FindNearestTriangle(q, out dsq, cap);
                double u = (t == DMesh3.InvalidID) ? cap : Math.Min(Math.Sqrt(dsq), cap);
                bool inside = u > reach && tree.IsInside(q);
                val = d - (inside ? -u : u);
                if (cached) cache[key] = val;
                return val;
            };
        }

        // why the refined contour second is less clean than the mesh first it would replace ("": it is not)
        static string refined_reject_reason(DualContouring dc, DMesh3 first, DMesh3 second, bool firstSelfFree)
        {
            if (second == null || second.TriangleCount == 0 || dc.NonManifoldTriangles != 0) return "not closed or non-manifold";
            if (!second.IsClosed() || second.VertexIndices().Any(v => second.IsBowtieVertex(v))) return "not closed or non-manifold";
            if (firstSelfFree && !dc.SelfIntersectionFree) return "self-intersecting";
            if (!MeshRobustRepair.HasDegenerateTriangles(first) && MeshRobustRepair.HasDegenerateTriangles(second)) return "degenerate triangle";
            return "";
        }

        [ThreadStatic] static long preferSparseNodesForTests;
        /// <summary> (internal) a dense grid of more nodes runs on the sparse grid (#3201); below it both take about the same time. Tests set it (0: the default). Thread-local </summary>
        internal static long PreferSparseNodes { get { return preferSparseNodesForTests > 0 ? preferSparseNodesForTests : 4000000; } set { preferSparseNodesForTests = value; } }

        /// <summary> (internal) the nodes prove that no part is left: the largest distance from the input among the nodes not known to be outside is below |d| less sqrt(3) / 2 h (u is 1-Lipschitz, a part left has a node of its cell within that of its deepest point) </summary>
        internal static bool NodesExcludeAPart(double maxInsideU, double ad, double h) { return maxInsideU < ad - 0.8661 * h; }

        bool fail(Status status, string because = null)
        {
            failedWith = status; failedBecause = because;
            ResultStatus = status;
            return false;
        }

        // the field at any point (only for DualContouring's fallbacks; the grid values and the Hermite data are computed above)
        class FieldImplicit : ImplicitFunction3d
        {
            public MeshOffset Owner; public DMeshAABBTree3 Tree; public double D;
            public double Value(ref Vector3d pt)
            {
                double dsq;
                int t = Tree.FindNearestTriangle(pt, out dsq);
                double ud = (t == DMesh3.InvalidID) ? 0 : Math.Sqrt(dsq);
                return D - (Tree.IsInside(pt) ? -ud : ud);
            }
        }

        /// <summary> (tests) the number of ends of grid edges whose distance was asked again on this thread since it was last reset </summary>
        [ThreadStatic] internal static long HermiteEndsAskedForTests;

        // the point of the offset surface on the grid edge from a (F > 0) to b (F < 0), by bracketed regula falsi with the
        // Illinois rule on F = d - side * u (u the unsigned distance; side is constant along the edge, see Compute), and the
        // outward normal of the offset solid there: side times the unit vector from the nearest input point
        // fa, fb: the values of the grid at a and b (NaN: not known); used where they are the field here, bit for bit (else asked again)
        internal static bool hermite(DMeshAABBTree3 tree, double d, double side, double cap, Vector3d a, Vector3d b, double fa, double fb, out Vector3d point, out Vector3d normal)
        {
            DMesh3 mesh = tree.Mesh;
            double dsq;
            int tid = DMesh3.InvalidID;
            if (!is_field_value(fa, d, side, cap)) { HermiteEndsAskedForTests++; tree.FindNearestTriangle(a, out dsq); fa = d - side * Math.Sqrt(dsq); }
            if (!is_field_value(fb, d, side, cap)) { HermiteEndsAskedForTests++; tree.FindNearestTriangle(b, out dsq); fb = d - side * Math.Sqrt(dsq); }
            double t0 = 0, t1 = 1, f0 = fa, f1 = fb;
            double len = (b - a).Length;
            double t = 0.5;
            point = Vector3d.Lerp(a, b, t);
            if (f0 > 0 && f1 < 0) {
                int keep = 0;
                for (int it = 0; it < 40; ++it) {
                    t = (f0 - f1 != 0) ? t0 + (t1 - t0) * f0 / (f0 - f1) : 0.5 * (t0 + t1);
                    if (!(t > t0 && t < t1)) t = 0.5 * (t0 + t1);
                    point = Vector3d.Lerp(a, b, t);
                    tid = tree.FindNearestTriangle(point, out dsq);
                    double ft = d - side * Math.Sqrt(dsq);
                    if (ft == 0 || (t1 - t0) * len <= 1e-9 * len) break;
                    if (ft > 0) { t0 = t; f0 = ft; if (keep == 1) f1 *= 0.5; keep = 1; }
                    else { t1 = t; f1 = ft; if (keep == -1) f0 *= 0.5; keep = -1; }
                    if (Math.Abs(ft) <= 1e-12 * Math.Abs(d)) break;
                }
            } else tid = tree.FindNearestTriangle(point, out dsq);
            normal = Vector3d.Zero;
            if (tid == DMesh3.InvalidID) return false;
            DistPoint3Triangle3 dist = MeshQueries.TriangleDistance(mesh, tid, point);
            Vector3d dir = point - dist.TriangleClosest;
            double l = dir.Length;
            if (!(l > 0)) return false;
            normal = (side / l) * dir;
            return true;
        }

        // is the node value f = d - (+-u) (u: the distance to the input, at most cap) the field d - side u: the same side, and not cut off at cap
        static bool is_field_value(double f, double d, double side, double cap)
        {
            double u = side * (d - f);
            return u > 0 && u < 0.999 * cap;
        }

        /// <summary>
        /// The band certificate of docs/design/MESH_OFFSET.md (section 4, option A item 3) for any surface: an upper bound B,
        /// proven, of |sd(x) - distance| over every point x of the triangles of surface, sd the signed distance to input
        /// (positive outside, by the parity of a ray: where input crosses itself or faces inward the bound holds too, but the side may not be the one meant). Triangles whose bound
        /// exceeds tolerance are split into 4 for the check, up to maxDepth times (extraCertDepth = 0; MeshOffset.Compute adds ExtraCertifyDepth when opted in &gt; 0). Returns false for invalid arguments
        /// (deviation infinite), also if input is not closed or a triangle of it has a vertex that is not finite: its signed distance jumps in free space, so no
        /// bound can be proven (#3873; all triangles count as uncertified); otherwise deviation is B and the result says whether B &lt;= tolerance. Not scale-normalized:
        /// the bound uses range-guarded hardware-double certified bounds (MO-1..MO-4, CTB-1/CTB-2) falling back to outward-rounded
        /// intervals outside the normal double range, so it is valid at any scale, while its value depends on the rounding there.
        /// </summary>
        public static bool CertifyBand(DMesh3 input, DMesh3 surface, double distance, double tolerance, out double deviation,
            out int uncertifiedTriangles, int maxDepth = 6, bool parallel = true)
        {
            deviation = double.PositiveInfinity; uncertifiedTriangles = 0;
            if (input == null || surface == null || input.TriangleCount == 0 || double.IsNaN(distance) || double.IsInfinity(distance)
                || !(tolerance >= 0) || maxDepth < 0)
                return false;
            if (!closed_and_finite(input)) { uncertifiedTriangles = surface.TriangleCount; return false; }
            var tree = new DMeshAABBTree3(input, true);
            deviation = band_deviation(input, tree, surface, distance, tolerance, maxDepth, parallel, out uncertifiedTriangles);
            return deviation <= tolerance && !double.IsInfinity(deviation);      // (no bound: not within an infinite tolerance either)
        }

        // The offset asks the input's tree for the nearest triangle millions of times: from a flat copy of the boxes, which the tree
        // makes after enough questions (DMeshAABBTree3.UseFlatNearest, #3369; about 53 bytes for each input triangle). Same answers.
        // Not for the trees of the result: they are many times larger, and the copy cost up to 60 MB there for a few percent of time.
        static DMeshAABBTree3 flat_nearest(DMeshAABBTree3 tree)
        {
            tree.UseFlatNearest = !PlainNearestForTests;
            NearestTreesForTests?.Add(tree);
            return tree;
        }
        [ThreadStatic] internal static bool PlainNearestForTests;
        [ThreadStatic] internal static List<DMeshAABBTree3> NearestTreesForTests;

        // Range guards for the hardware-double certified fast paths in CertifyBand (MO-1..MO-4 in bounds.py)
        const double NormalSqLo = 1e-290;
        const double NormalSqHi = 1e290;
        const double NormalLinLo = 1e-140;
        const double NormalLinHi = 1e140;

        readonly struct CertLeaf
        {
            public readonly Vector3d L0, L1, L2;
            public readonly SignWitness Witness;
            public readonly double Dev;
            public CertLeaf(Vector3d l0, Vector3d l1, Vector3d l2, SignWitness witness, double dev)
            {
                L0 = l0; L1 = l1; L2 = l2; Witness = witness; Dev = dev;
            }
        }

        sealed class ExtraCertCollector
        {
            public List<CertLeaf> Leaves;
            public double MaxCertDev;
            public bool Aborted;
            public void Reset()
            {
                if (Leaves == null) Leaves = new List<CertLeaf>();
                else Leaves.Clear();
                MaxCertDev = 0;
                Aborted = false;
            }
        }

        // Per-thread reusable traversal state for signed_distance_bounds (zero heap allocations per query; completely reset per call)
        sealed class BandQueryState
        {
            public readonly PieceBound Piece = new PieceBound();
            public bool WholePieces;                    // (a closed input only: elsewhere a piece off the input can have two sides)
            public readonly DMesh3 Mesh;
            public Vector3d C;
            public double ULo, ULoSq;
            public readonly DMeshAABBTree3.TreeTraversal Trav;
            public readonly Func<double> Reach;
            // (the first pass) the largest bound of a part of the triangle in work that stopped as failing: no other part with a bound up to it has to be split, since neither the
            // triangle's bound (the largest of its parts) nor its failing can change. Negative infinity: not used
            public double FailedDev = double.NegativeInfinity;
            /// <summary> (the tightening) a sub-triangle whose bound is at most this cannot change the largest one: it is not split </summary>
            public double Floor = double.NegativeInfinity;
            public long Evals;      // the distances asked, since it was last set to 0 (a bound of a piece as a whole counts as PieceEvaluations)
            public ExtraCertCollector Collector;
            public bool HasEvalBudget;
            public long EvalsRemaining;
            public bool BudgetExhausted;
            // the last sign this thread proved, with its ball. The side of a point is a fact of a CLOSED input, so which centres
            // a thread saw before cannot change a result (closed and finite input); it only saves the ray cast (neighbouring triangles are far closer
            // to each other than to the input, #3201). On an open input (refused before, only tests get here with one) the parity is not
            // constant on a ball off the mesh, so Last is not used there: the result would depend on the thread schedule
            public SignWitness Last;
            public readonly bool ShareSigns;
            public readonly NearbyTriangles Nearby;     // (null: every query asks the tree)

            public BandQueryState(DMesh3 mesh, bool shareSigns, NearbyTriangles nearby = null)
            {
                Nearby = nearby;
                ShareSigns = shareSigns;
                Mesh = mesh;
                Reach = () => ULoSq;
                Trav = new DMeshAABBTree3.TreeTraversal {
                    NextBoxDF = (box, depth) => box_lower_sq(box, C) <= ULoSq,
                    NextTriangleF = (t) => {
                        double lo = triangle_lower_pruned(Mesh, t, C, ULoSq);
                        if (lo < ULo) { ULo = lo; ULoSq = ExactInterval.Up(lo * lo); }
                    }
                };
            }
        }

        // Mesh-free ball witness (C, ULo, Sign) for ball-connected sign propagation in triangle_deviation:
        // when Sign != 0 and ULo < +Inf, the open ball B(C, ULo) is disjoint from the closed input mesh,
        // so every point q with LengthUpper(q, C) < ULo has IsInside(q) == (Sign < 0).
        // Bundled as one struct so (C, ULo, Sign) cannot be mismatched across recursive splits.
        struct SignWitness
        {
            public readonly Vector3d C;
            public readonly double ULo;
            public readonly int Sign;
            public SignWitness(Vector3d c, double uLo, int sign) { C = c; ULo = uLo; Sign = sign; }
            public int KnownSignAt(Vector3d q)
            {
                return (Sign != 0 && ULo < double.PositiveInfinity && CertifiedTriangleBounds.LengthUpper(q, C) < ULo) ? Sign : 0;
            }
        }

        const int MaxExtraLeavesPerTri = 8192;
        const long MaxTotalExtraEvals = 524288;

        static bool finite_vertex(Vector3d p) { return MathUtil.IsFinite(p.x) && MathUtil.IsFinite(p.y) && MathUtil.IsFinite(p.z); }

        // the inputs with a signed distance that the certificate can bound: a triangle with a NaN or infinite vertex is crossed by no ray, so such a mesh behaves as open
        static bool closed_and_finite(DMesh3 mesh)
        {
            return mesh.IsClosed() && mesh.TriangleIndices().All(t => {
                Index3i v = mesh.GetTriangle(t);
                return finite_vertex(mesh.GetVertex(v.a)) && finite_vertex(mesh.GetVertex(v.b)) && finite_vertex(mesh.GetVertex(v.c));
            });
        }

        // the edge of a block of NearbyTriangles, in mean edges of the surface (its size changes the time only, not the result). (tests) 0: the tree alone
        internal static double NearbyBlockEdges = 4;
        // (tests, on the thread that calls: the count of the distances depends on it) false: a failing triangle is split to the end all the same (the time only, not the result)
        [ThreadStatic] static bool splitFailed;
        internal static bool StopFailed { get { return !splitFailed; } set { splitFailed = !value; } }
        // (tests, on the thread that calls) true: the tightening of BandDeviation leaves nothing out
        [ThreadStatic] internal static bool TightenAll;
        // (tests) false: never the bounds of DMeshAABBTree3.UseDirectionBoundsIfTheyPay (they change the time only; the certificate's bounds can differ slightly on
        // extremely thin needles, and stay valid)
        internal bool ThinTriangleBounds = true;
        internal bool UsedThinTriangleBounds;

        // the edge of the equilateral triangle with the mean area of the surface's triangles (0 or not finite: no blocks)
        static double mean_edge(DMesh3 surface, int[] tris)
        {
            double area = 0;
            for (int i = 0; i < tris.Length; ++i) area += surface.GetTriArea(tris[i]);
            return (tris.Length == 0) ? 0 : Math.Sqrt(2.3094 * area / tris.Length);
        }

        // The distances band_deviation may still ask. Which triangles are done when it runs out depends on the threads, but whether it does not: the count is the same for any number of
        // them (of the tightening, whose batches are larger with more cores, only the triangles that one thread would tighten count)
        // The bound of a piece as a whole asks every triangle near the piece for a gap: it takes the time of about this many distances (#3894)
        internal const int PieceEvaluations = 4;
        internal sealed class BandWork { public long Left; public bool Over; }

        // limitFor: surface is a part of a mesh of so many triangles, which holds all that can fail: the limit of the tightening is that of the whole mesh
        internal static double band_deviation(DMesh3 input, DMeshAABBTree3 tree, DMesh3 surface, double d, double tol, int maxDepth, bool parallel,
            out int uncertified, List<int> badTriangles = null, int extraCertDepth = 0, Func<bool> cancelF = null, double[] perTriangle = null, int limitFor = 0, BandWork work = null)
        {
            int[] tris = surface.TriangleIndices().ToArray();
            double[] dev = new double[tris.Length];
            bool[] bad = new bool[tris.Length];
            // Overflow-proof: never compute maxDepth + extraCertDepth when maxDepth >= 12 (also prevents shallower re-run).
            int extra = (maxDepth >= 12 || extraCertDepth <= 0) ? 0 : Math.Min(extraCertDepth, 12 - maxDepth);
            bool closed = closed_and_finite(input);      // (always true in the library: Compute and CertifyBand refuse other inputs)
            bool cancelled = false;
            long used = 0;
            double failedFrom = StopFailed ? 0 : double.NegativeInfinity;      // (read here, not on the threads of the loop)
            double block = closed ? NearbyBlockEdges * mean_edge(surface, tris) : 0;
            var visitOrder = (block > 0) ? new DMeshAABBTree3.NearestOrder(tree) : null;
            bool whole = closed && !CentreBoundsOnlyForTests;
            Func<BandQueryState> newState = () => new BandQueryState(input, closed, (visitOrder != null) ? new NearbyTriangles(input, tree, visitOrder, block) : null) { WholePieces = whole };
            Action<int, BandQueryState> one = (ti, st) => {
                if (cancelled) return;
                if (cancelF != null && (ti & 15) == 0 && cancelF()) { cancelled = true; return; }      // (many triangles at a large distance take minutes)
                Index3i t = surface.GetTriangle(tris[ti]);
                Vector3d v0 = surface.GetVertex(t.a), v1 = surface.GetVertex(t.b), v2 = surface.GetVertex(t.c);
                bool ok;
                st.FailedDev = failedFrom;
                st.Evals = 0;
                dev[ti] = triangle_deviation(st, tree, v0, v1, v2, new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(0, 0, 1),
                    d, tol, maxDepth, default(SignWitness), -2, out ok);
                bad[ti] = !ok;
                if (work != null && System.Threading.Interlocked.Add(ref used, st.Evals) > work.Left) cancelled = true;
            };
            Func<bool> over = () => {
                if (work == null || used <= work.Left) return false;
                work.Over = true; work.Left = 0;
                return true;
            };
            // (each triangle's result is its own, so the order does not matter, except for the time)
            int[] byBlock = (visitOrder != null && visitOrder.Valid) ? NearbyTriangles.ByBlock(surface, tris, block) : null;
            Action<int, BandQueryState> inOrder = (i, st) => one((byBlock != null) ? byBlock[i] : i, st);
            if (parallel) {
                gParallel.ForRange(tris.Length, newState, inOrder);
            } else {
                var st = newState();
                for (int i = 0; i < tris.Length; ++i) inOrder(i, st);
            }
            if (over() || cancelled) {      // (not all triangles were measured: nothing is certified)
                uncertified = tris.Length;
                return double.PositiveInfinity;
            }
            Action keep = () => { if (perTriangle != null) for (int i = 0; i < tris.Length; ++i) perTriangle[tris[i]] = dev[i]; };
            keep();
            double m = 0;
            uncertified = 0;
            bool nan = false;
            if (badTriangles != null)
                for (int i = 0; i < tris.Length; ++i) if (bad[i]) badTriangles.Add(tris[i]);
            for (int i = 0; i < tris.Length; ++i) {
                if (double.IsNaN(dev[i])) nan = true;      // (not expected: triangle_deviation maps NaN to infinity)
                else if (dev[i] > m) m = dev[i];
                if (bad[i]) uncertified++;
            }
            if (nan) return double.PositiveInfinity;
            if (uncertified == 0) { if (work != null) work.Left -= used; return m; }
            // #3134 K4 Step 1 (acute-tip certificate looseness, AUROC 0.789; 8/8 Wave C1 defects had sampled error < tol):
            // when only a bounded count of triangles fail (<= 64 + tris/50), collect and continue only their depth-0 leaves
            // (where every leaf had centre <= tol) for up to `extra` more levels under the exact same proven stop rule (tighten = -2).
            // Runs serially in deterministic (dev desc, index asc) order using a single reused collector (zero pass-1 allocation)
            // under a per-call eval budget (MaxTotalExtraEvals; up to 4x per Compute() with RefineUncertified, more with FallbackToFinerCell)
            // and CancelF, guaranteeing bit-identical serial == parallel results and zero bound weakening
            // (zero mesh change only when RefineUncertified and FallbackToFinerCell are both false).
            if (extra > 0) {
                int certCap = 64 + tris.Length / 50;
                if (uncertified <= certCap) {
                    var certOrder = new List<int>(uncertified);
                    for (int i = 0; i < tris.Length; ++i)
                        if (bad[i]) certOrder.Add(i);
                    certOrder.Sort((a, b) => { int c = dev[b].CompareTo(dev[a]); return c != 0 ? c : a.CompareTo(b); });
                    var collector = new ExtraCertCollector();
                    var st = newState();
                    st.HasEvalBudget = true;
                    st.EvalsRemaining = MaxTotalExtraEvals;
                    bool changed = false;
                    for (int idx = 0; idx < certOrder.Count; ++idx) {
                        if (st.EvalsRemaining <= 0 || (cancelF != null && cancelF())) break;
                        int ti = certOrder[idx];
                        Index3i tr = surface.GetTriangle(tris[ti]);
                        Vector3d v0 = surface.GetVertex(tr.a), v1 = surface.GetVertex(tr.b), v2 = surface.GetVertex(tr.c);
                        collector.Reset();
                        st.Collector = collector;
                        st.BudgetExhausted = false;
                        bool ignoredOk;
                        triangle_deviation(st, tree, v0, v1, v2, new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(0, 0, 1),
                            d, tol, maxDepth, default(SignWitness), -2, out ignoredOk);
                        st.Collector = null;
                        if (st.BudgetExhausted || (cancelF != null && cancelF())) break;
                        if (collector.Aborted || collector.Leaves.Count == 0) continue;
                        List<CertLeaf> leaves = collector.Leaves;
                        bool allOk = true;
                        bool completed = true;
                        double maxLeafDev = 0;
                        for (int li = 0; li < leaves.Count; ++li) {
                            if (st.EvalsRemaining <= 0 || (cancelF != null && cancelF())) { completed = false; break; }
                            CertLeaf lf = leaves[li];
                            bool leafOk;
                            st.BudgetExhausted = false;
                            double e = triangle_deviation(st, tree, v0, v1, v2, lf.L0, lf.L1, lf.L2, d, tol, extra, lf.Witness, -2, out leafOk);
                            if (st.BudgetExhausted) { completed = false; break; }
                            double best = double.IsNaN(e) ? lf.Dev : Math.Min(lf.Dev, e);
                            if (best > maxLeafDev) maxLeafDev = best;
                            if (!leafOk || !(best <= tol)) allOk = false;
                        }
                        if (!completed) break;
                        double newDev = Math.Max(collector.MaxCertDev, maxLeafDev);
                        if (allOk && newDev <= tol) {
                            dev[ti] = newDev;
                            bad[ti] = false;
                            changed = true;
                        } else if (newDev < dev[ti]) {
                            dev[ti] = newDev;
                            changed = true;
                        }
                    }
                    used += st.Evals;      // (more than the budget lost: a bound of a piece as a whole counts here, but does not shorten that pass)
                    if (over()) { uncertified = tris.Length; return double.PositiveInfinity; }
                    if (changed) {
                        keep();
                        m = 0; uncertified = 0;
                        if (badTriangles != null) badTriangles.Clear();
                        for (int i = 0; i < tris.Length; ++i) {
                            if (dev[i] > m) m = dev[i];
                            if (bad[i]) {
                                uncertified++;
                                if (badTriangles != null) badTriangles.Add(tris[i]);
                            }
                        }
                        if (uncertified == 0) { if (work != null) work.Left -= used; return m; }
                    }
                }
            }
            // The deviation of a result that fails (#2623): a failing triangle's bound above is the error at the centre of the sub-triangle where it
            // stopped plus that sub-triangle's radius. Each is tightened (triangle_deviation, tighten mode: three more levels where a centre is beyond
            // the tolerance; the bound is the smaller of its own and its children's maximum, both proven), but lazily: in the order of the bound
            // (largest first, ties by index), only while the next triangle's bound is above the largest tightened one (the tightened bound of every
            // other triangle is at most its own, so the maximum is the same as tightening all of them), and at most Cap triangles (64 + 1/50 of
            // the triangles), the rest keeping their own bound. So the number is tight where at most Cap triangles fail or the early stop is reached
            // (Thingi10K insets: 0.01 to 0.8 % of the triangles), and between the tight number and the first pass's where more fail (eg a tolerance
            // far below the surface's accuracy). The cost is bounded: a tightened triangle re-runs its first-pass subtree and adds 84 evaluations per
            // sub-triangle that stopped on the centre rule, so at most Cap times (85 times its first-pass cost) in all, about 1.7 evaluations per
            // triangle of the surface when the failing triangles stop at the root. The order and the cap do not depend on the threads (batches of the
            // order), so the result is the same serial and parallel.
            var order = new List<int>();
            double nonBad = 0;
            for (int i = 0; i < tris.Length; ++i) {
                if (bad[i]) order.Add(i);
                else if (dev[i] > nonBad) nonBad = dev[i];
            }
            order.Sort((a, b) => { int c = dev[b].CompareTo(dev[a]); return c != 0 ? c : a.CompareTo(b); });
            int cap = 64 + Math.Max(limitFor, tris.Length) / 50;
            // (more failing triangles than the cap, and the first one beyond it as high as the highest: the cap cannot lower the maximum, nothing to do)
            if (order.Count > cap && dev[order[cap]] >= dev[order[0]]) cap = 0;
            int batch = parallel ? Math.Max(8, 4 * Environment.ProcessorCount) : 1;
            double tight = 0, unprocessed = 0;
            // the bound of the first triangle beyond the cap enters the maximum anyway: a sub-triangle with a bound up to it is not split, its own bound is proven too. (Over needles, or
            // far from the origin, the computed bound of a part can be above that of the part it lies in: there the number is the lower one. On an open input the sign can jump inside a
            // part, so nothing is left out. The bounds tightened so far are not used: how many there are depends on the size of the batches, so on the number of cores)
            double floor = (!TightenAll && closed && cap < order.Count) ? dev[order[cap]] : double.NegativeInfinity;
            int pos = 0;
            while (pos < order.Count) {
                if (dev[order[pos]] <= tight) break;
                if (pos >= cap) { unprocessed = dev[order[pos]]; break; }
                int n = Math.Min(batch, Math.Min(order.Count - pos, cap - pos));
                double[] t = new double[n];
                long[] evals = new long[n];
                int start = pos;
                Action<int, BandQueryState> tightenOne = (k, st) => {
                    st.Floor = floor; st.Evals = 0;
                    int ti = order[start + k];
                    Index3i tr = surface.GetTriangle(tris[ti]);
                    bool ignored;
                    t[k] = triangle_deviation(st, tree, surface.GetVertex(tr.a), surface.GetVertex(tr.b), surface.GetVertex(tr.c),
                        new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(0, 0, 1), d, tol, maxDepth, default(SignWitness), -1, out ignored);
                    evals[k] = st.Evals;
                };
                if (parallel && n > 1) gParallel.ForRange(n, newState, tightenOne);
                else { var st = newState(); for (int k = 0; k < n; ++k) tightenOne(k, st); }
                for (int k = 0; k < n; ++k) {
                    if (dev[order[start + k]] > tight) used += evals[k];
                    double tk = Math.Min(t[k], dev[order[start + k]]);
                    if (tk > tight) tight = tk;
                }
                pos += n;
                if (over()) { uncertified = tris.Length; return double.PositiveInfinity; }
            }
            if (work != null) work.Left -= used;
            m = Math.Max(nonBad, Math.Max(tight, unprocessed));
            // a failing triangle keeps BandDeviation above the tolerance (CertifyBand compares them): its tightened bound is at least about its centre's, which
            // is above it, up to rounding; raising a proven upper bound by an ulp is still one
            if (!(m > tol)) m = JustAbove(tol);
            return m;
        }

        /// <summary> (internal, tests) a double above tol (finite, at least 0) by a few ulps, also for 0 and subnormal values </summary>
        internal static double JustAbove(double tol) { return tol + Math.Max(tol * 4.5e-16, double.Epsilon); }

        // the exact point sum_i l_i v_i (barycentric l exact dyadic doubles summing to 1) as an interval box
        static void box_of(Vector3d v0, Vector3d v1, Vector3d v2, Vector3d l, out ExactInterval x, out ExactInterval y, out ExactInterval z)
        {
            ExactInterval l0 = ExactInterval.Of(l.x), l1 = ExactInterval.Of(l.y), l2 = ExactInterval.Of(l.z);
            x = l0 * ExactInterval.Of(v0.x) + l1 * ExactInterval.Of(v1.x) + l2 * ExactInterval.Of(v2.x);
            y = l0 * ExactInterval.Of(v0.y) + l1 * ExactInterval.Of(v1.y) + l2 * ExactInterval.Of(v2.y);
            z = l0 * ExactInterval.Of(v0.z) + l1 * ExactInterval.Of(v1.z) + l2 * ExactInterval.Of(v2.z);
        }

        // upper bound of the distance from c to any point of the box (x, y, z)
        static double box_radius(Vector3d c, ExactInterval x, ExactInterval y, ExactInterval z)
        {
            ExactInterval dx = x - ExactInterval.Of(c.x), dy = y - ExactInterval.Of(c.y), dz = z - ExactInterval.Of(c.z);
            ExactInterval sq = ExactInterval.Square(dx) + ExactInterval.Square(dy) + ExactInterval.Square(dz);
            return sqrt_up(sq.Hi);
        }

        // certified upper bound of |c - (l.x v0 + l.y v1 + l.z v2)| (MO-3 in bounds.py):
        // uses CTB-1 (LengthUpper) at exact corners, range-guarded hardware-double fast path inside (NormalLinLo, NormalLinHi),
        // and falls back to outward-rounded box_of + box_radius outside
        internal static double bary_radius_upper(Vector3d c, Vector3d v0, Vector3d v1, Vector3d v2, Vector3d l)
        {
            if (l.x == 1.0 && l.y == 0.0 && l.z == 0.0) return CertifiedTriangleBounds.LengthUpper(c, v0);
            if (l.x == 0.0 && l.y == 1.0 && l.z == 0.0) return CertifiedTriangleBounds.LengthUpper(c, v1);
            if (l.x == 0.0 && l.y == 0.0 && l.z == 1.0) return CertifiedTriangleBounds.LengthUpper(c, v2);
            double a0x = l.x * v0.x, a1x = l.y * v1.x, a2x = l.z * v2.x, qx = a0x + a1x + a2x;
            double a0y = l.x * v0.y, a1y = l.y * v1.y, a2y = l.z * v2.y, qy = a0y + a1y + a2y;
            double a0z = l.x * v0.z, a1z = l.y * v1.z, a2z = l.z * v2.z, qz = a0z + a1z + a2z;
            double e = (Math.Abs(a0x) + Math.Abs(a1x) + Math.Abs(a2x))
                     + (Math.Abs(a0y) + Math.Abs(a1y) + Math.Abs(a2y))
                     + (Math.Abs(a0z) + Math.Abs(a1z) + Math.Abs(a2z));
            double rx = c.x - qx, ry = c.y - qy, rz = c.z - qz;
            double r2 = rx * rx + ry * ry + rz * rz;
            if (e > NormalLinLo && e < NormalLinHi && r2 < NormalSqHi)
                return Math.Sqrt(r2) * (1.0 + 1e-15) + 5e-16 * e;
            ExactInterval bx, by, bz;
            box_of(v0, v1, v2, l, out bx, out by, out bz);
            return box_radius(c, bx, by, bz);
        }

        static double sqrt_up(double x) { return (x <= 0) ? 0 : ExactInterval.Up(Math.Sqrt(x)); }

        // bound of |sd - d| on the sub-triangle with barycentric corners l0, l1, l2 of (v0, v1, v2); ok if it is <= tol.
        // parent: mesh-free ball witness B(parent.C, parent.ULo) disjoint from input, allowing sign reuse when LengthUpper(c, parent.C) < parent.ULo.
        static double triangle_deviation(BandQueryState st, DMeshAABBTree3 tree, Vector3d v0, Vector3d v1, Vector3d v2,
            Vector3d l0, Vector3d l1, Vector3d l2, double d, double tol, int depth, SignWitness parent, int tighten, out bool ok)
        {
            if (st.HasEvalBudget) {
                if (st.EvalsRemaining <= 0) { st.BudgetExhausted = true; ok = false; return double.PositiveInfinity; }
                st.EvalsRemaining--;
            }
            BandEvaluationsForTests++; st.Evals++;
            // any finite point serves as the centre: the rounded barycentric centroid (falling back to box_of midpoints if non-finite)
            Vector3d p0 = l0.x * v0 + l0.y * v1 + l0.z * v2;
            Vector3d p1 = l1.x * v0 + l1.y * v1 + l1.z * v2;
            Vector3d p2 = l2.x * v0 + l2.y * v1 + l2.z * v2;
            Vector3d c = (1.0 / 3.0) * (p0 + p1 + p2);
            if (!MathUtil.IsFinite(c.x) || !MathUtil.IsFinite(c.y) || !MathUtil.IsFinite(c.z)) {
                ExactInterval ax, ay, az, bx, by, bz, cx, cy, cz;
                box_of(v0, v1, v2, l0, out ax, out ay, out az);
                box_of(v0, v1, v2, l1, out bx, out by, out bz);
                box_of(v0, v1, v2, l2, out cx, out cy, out cz);
                c = (1.0 / 3.0) * new Vector3d(0.5 * (ax.Lo + ax.Hi) + 0.5 * (bx.Lo + bx.Hi) + 0.5 * (cx.Lo + cx.Hi),
                    0.5 * (ay.Lo + ay.Hi) + 0.5 * (by.Lo + by.Hi) + 0.5 * (cy.Lo + cy.Hi),
                    0.5 * (az.Lo + az.Hi) + 0.5 * (bz.Lo + bz.Hi) + 0.5 * (cz.Lo + cz.Hi));
            }
            // every point of the sub-triangle is a convex combination of its exact corners: within r of c
            double r = Math.Max(bary_radius_upper(c, v0, v1, v2, l0),
                       Math.Max(bary_radius_upper(c, v0, v1, v2, l1),
                                bary_radius_upper(c, v0, v1, v2, l2)));
            int knownSign = parent.KnownSignAt(c);
            if (knownSign == 0) knownSign = st.Last.KnownSignAt(c);
            double sLo, sHi, uLoOut;
            int signOut;
            signed_distance_bounds(st, tree, c, knownSign, out sLo, out sHi, out uLoOut, out signOut);
            if (signOut != 0 && st.ShareSigns) st.Last = new SignWitness(c, uLoOut, signOut);
            // sd is 1-Lipschitz: sd(x) in [sLo - r, sHi + r] on the sub-triangle
            ExactInterval R = ExactInterval.Of(r), D = ExactInterval.Of(d);
            double dev = Math.Max((ExactInterval.Of(sHi) + R - D).Hi, (D - ExactInterval.Of(sLo) + R).Hi);
            if (double.IsNaN(dev)) dev = double.PositiveInfinity;
            // stop where the bound holds or at the depth limit. Where the centre alone (r = 0) is already beyond the tolerance, the sub-triangle
            // cannot be certified by splitting (in practice: the children's bounds are at most dev, and the centre child re-evaluates the same centre),
            // but its bound dev = centre + r is inflated by the radius r of the sub-triangle at which it stopped, and BandDeviation (the maximum) would
            // report that, not how far the surface is off (#2623: 0.22-0.32 d reported for a measured 0.12-0.17 d). Mode tighten = -2 (the first pass of
            // band_deviation) stops there as before and reports the sub-triangle as failing; mode -1 (the tightening of a failing triangle, which
            // band_deviation runs lazily) splits it TightenDepth more levels, within the depth limit, for the number only: its bound is the smaller of its
            // own and the largest of its children's (both are proven upper bounds, so is the minimum). tighten >= 0: the levels left in that mode.
            double centre = Math.Max((ExactInterval.Of(sHi) - D).Hi, (D - ExactInterval.Of(sLo)).Hi);
            if (dev <= st.FailedDev && dev > tol) { ok = false; return dev; }
            // the centre is good and the radius too large: the bound for the sub-triangle as a whole, which does not need a radius below the tolerance (#3894)
            if (dev > tol && dev > st.Floor && centre <= tol && signOut != 0 && st.WholePieces) {
                st.Evals += PieceEvaluations; PieceBoundsForTests++;
                double off = Math.Max(bary_radius_upper(p0, v0, v1, v2, l0), Math.Max(bary_radius_upper(p1, v0, v1, v2, l1), bary_radius_upper(p2, v0, v1, v2, l2)));
                dev = Math.Min(dev, st.Piece.Deviation(st.Mesh, tree, st.Nearby, p0, p1, p2, off, c, r, (signOut > 0) ? sHi : -sLo, signOut, d, tol));
            }
            if (dev <= st.Floor) { ok = dev <= tol; return dev; }
            if (dev <= tol || depth == 0 || tighten == 0 || (tighten == -2 && !(centre <= tol))) {
                ok = dev <= tol;
                if (!ok && st.FailedDev >= 0) st.FailedDev = Math.Max(st.FailedDev, dev);
                if (st.Collector != null) {
                    if (ok) {
                        if (dev > st.Collector.MaxCertDev) st.Collector.MaxCertDev = dev;
                    } else if (depth == 0 && centre <= tol && !st.Collector.Aborted && st.Collector.Leaves.Count < MaxExtraLeavesPerTri) {
                        st.Collector.Leaves.Add(new CertLeaf(l0, l1, l2, parent, dev));
                    } else {
                        st.Collector.Aborted = true;
                        st.Collector.Leaves.Clear();
                    }
                }
                return dev;
            }
            int childTighten = tighten;
            if (tighten > 0) childTighten = tighten - 1;
            else if (tighten == -1 && !(centre <= tol)) childTighten = TightenDepth - 1;
            Vector3d m01 = 0.5 * (l0 + l1), m12 = 0.5 * (l1 + l2), m20 = 0.5 * (l2 + l0);   // exact: halves of dyadic numbers
            SignWitness next = (signOut != 0) ? new SignWitness(c, uLoOut, signOut) : parent;
            bool o0, o1, o2, o3;
            double e0 = triangle_deviation(st, tree, v0, v1, v2, l0, m01, m20, d, tol, depth - 1, next, childTighten, out o0);
            double e1 = triangle_deviation(st, tree, v0, v1, v2, m01, l1, m12, d, tol, depth - 1, next, childTighten, out o1);
            double e2 = triangle_deviation(st, tree, v0, v1, v2, m20, m12, l2, d, tol, depth - 1, next, childTighten, out o2);
            double e3 = triangle_deviation(st, tree, v0, v1, v2, m01, m12, m20, d, tol, depth - 1, next, childTighten, out o3);
            double children = Math.Max(Math.Max(e0, e1), Math.Max(e2, e3));
            if (childTighten != tighten) {     // (this sub-triangle is in the tightening, or enters it: its bound is the better of the two)
                double best = Math.Min(dev, children);
                ok = best <= tol;
                return best;
            }
            ok = o0 && o1 && o2 && o3;
            return children;
        }

        /// <summary> (tests) the number of signed distance bound evaluations (triangle_deviation calls) on this thread since it was last reset </summary>
        [ThreadStatic] internal static long BandEvaluationsForTests;
        /// <summary> (tests) the number of bounds of a piece as a whole on this thread since it was last reset </summary>
        [ThreadStatic] internal static long PieceBoundsForTests;
        /// <summary> (tests) the number of ray casts the band certificate made for a sign on this thread since it was last reset </summary>
        [ThreadStatic] internal static long BandRayCastsForTests;

        /// <summary> levels a sub-triangle whose centre alone is beyond the tolerance is split further, for a tight BandDeviation only (see triangle_deviation) </summary>
        const int TightenDepth = 3;

        /// <summary>
        /// Proven bounds sLo &lt;= sd(c) &lt;= sHi of the signed distance from c to the closed mesh (tree over it): the distance to an
        /// explicit point of the nearest triangle from above; from below, for every triangle whose box can be that close, the
        /// support bound w . (c - x) / |w| &lt;= |c - x| over its corners x (w from c towards the triangle's nearest point); the sign
        /// from the exact crossing parity where c is provably off the mesh (else [-sHi, sHi]).
        /// </summary>
        internal static void signed_distance_bounds(DMesh3 mesh, DMeshAABBTree3 tree, Vector3d c, out double sLo, out double sHi)
        {
            var st = new BandQueryState(mesh, false);
            signed_distance_bounds(st, tree, c, 0, out sLo, out sHi, out _, out _);
        }

        static void signed_distance_bounds(BandQueryState st, DMeshAABBTree3 tree, Vector3d c, int knownSign,
            out double sLo, out double sHi, out double uLoOut, out int signOut)
        {
            double uLo, uHi;
            if (st.Nearby == null || !st.Nearby.TryBounds(c, out uLo, out uHi)) {
                double dsq;
                int tid = tree.FindNearestTriangle(c, out dsq);
                if (tid == DMesh3.InvalidID) { sLo = double.NegativeInfinity; sHi = double.PositiveInfinity; uLoOut = 0; signOut = 0; return; }
                uHi = triangle_upper(st.Mesh, tid, c);
                st.C = c;
                st.ULo = uHi;
                st.ULoSq = ExactInterval.Up(uHi * uHi);
                if (tree.HasDirectionBounds) tree.DoTraversalNear(st.Trav, c, st.Reach);
                else tree.DoTraversal(st.Trav);
                uLo = st.ULo;
            }
            uLoOut = uLo;
            if (!(uLo > 0)) { sLo = -uHi; sHi = uHi; signOut = 0; return; }
            if (knownSign == 0) BandRayCastsForTests++;
            bool inside = (knownSign != 0) ? (knownSign < 0) : tree.IsInside(c);
            signOut = inside ? -1 : 1;
            if (inside) { sLo = -uHi; sHi = -uLo; }
            else { sLo = uLo; sHi = uHi; }
        }

        // lower bound of the squared distance from c to the box (MO-1 in bounds.py):
        // range-guarded hardware-double fast path with 3e-15*mag slack (>= 8 ulp(mag) + diff/sub roundings),
        // falling back to ExactInterval outside (NormalSqLo, NormalSqHi)
        internal static double box_lower_sq(AxisAlignedBox3d box, Vector3d c)
        {
            double magx = Math.Max(Math.Abs(c.x), Math.Max(Math.Abs(box.Min.x), Math.Abs(box.Max.x)));
            double gx = (c.x < box.Min.x) ? (box.Min.x - c.x) : ((c.x > box.Max.x) ? (c.x - box.Max.x) : 0);
            gx -= 3e-15 * magx;
            if (!(gx > 0)) gx = 0;

            double magy = Math.Max(Math.Abs(c.y), Math.Max(Math.Abs(box.Min.y), Math.Abs(box.Max.y)));
            double gy = (c.y < box.Min.y) ? (box.Min.y - c.y) : ((c.y > box.Max.y) ? (c.y - box.Max.y) : 0);
            gy -= 3e-15 * magy;
            if (!(gy > 0)) gy = 0;

            double magz = Math.Max(Math.Abs(c.z), Math.Max(Math.Abs(box.Min.z), Math.Abs(box.Max.z)));
            double gz = (c.z < box.Min.z) ? (box.Min.z - c.z) : ((c.z > box.Max.z) ? (c.z - box.Max.z) : 0);
            gz -= 3e-15 * magz;
            if (!(gz > 0)) gz = 0;

            if (magx < double.PositiveInfinity && magy < double.PositiveInfinity && magz < double.PositiveInfinity) {
                double s = gx * gx + gy * gy + gz * gz;
                if (s > NormalSqLo && s < NormalSqHi)
                    return s * (1.0 - 1e-15);
                if (s == 0)
                    return 0;
            }
            return box_lower_sq_interval(box, c);
        }

        static double box_lower_sq_interval(AxisAlignedBox3d box, Vector3d c)
        {
            // the tree's boxes are padded by 2^-40 of the root's magnitude against the rounding of their centre / extent form;
            // a further slack of 8 units in the last place of the coordinates covers that form here as well
            double s = 0;
            for (int a = 0; a < 3; ++a) {
                double mag = Math.Max(Math.Abs(c[a]), Math.Max(Math.Abs(box.Min[a]), Math.Abs(box.Max[a])));
                if (!(mag < double.PositiveInfinity)) return 0;
                double slack = 8 * (ExactInterval.Up(mag) - mag);
                double lo = Math.Max(0, Math.Max((ExactInterval.Of(box.Min[a]) - ExactInterval.Of(c[a])).Lo, (ExactInterval.Of(c[a]) - ExactInterval.Of(box.Max[a])).Lo));
                lo = Math.Max(0, ExactInterval.Down(lo - slack));
                s = ExactInterval.Down(s + ExactInterval.Down(lo * lo));
            }
            return Math.Max(0, s);
        }

        // upper bound of the distance from c to the triangle: delegates to CertifiedTriangleBounds.PointTriangleUpper (CTB-2)
        internal static double triangle_upper(DMesh3 mesh, int tid, Vector3d c)
        {
            Triangle3d tri = new Triangle3d();
            mesh.GetTriVertices(tid, ref tri.V0, ref tri.V1, ref tri.V2);
            Vector3d q, bary;
            DistPoint3Triangle3.DistanceSqr(ref c, ref tri, out q, out bary);
            return CertifiedTriangleBounds.PointTriangleUpper(c, tri.V0, tri.V1, tri.V2, bary.y, bary.z);
        }

        // certified lower bound of squared distance from p to the AABB of (a, b, c) (MO-4 in bounds.py; returns 0 outside normal range or on NaN)
        internal static double tri_aabb_lower_sq(Vector3d a, Vector3d b, Vector3d c, Vector3d p)
        {
            double lox = Math.Min(a.x, Math.Min(b.x, c.x)), hix = Math.Max(a.x, Math.Max(b.x, c.x));
            double gx = (p.x < lox) ? (lox - p.x) : ((p.x > hix) ? (p.x - hix) : 0);
            double loy = Math.Min(a.y, Math.Min(b.y, c.y)), hiy = Math.Max(a.y, Math.Max(b.y, c.y));
            double gy = (p.y < loy) ? (loy - p.y) : ((p.y > hiy) ? (p.y - hiy) : 0);
            double loz = Math.Min(a.z, Math.Min(b.z, c.z)), hiz = Math.Max(a.z, Math.Max(b.z, c.z));
            double gz = (p.z < loz) ? (loz - p.z) : ((p.z > hiz) ? (p.z - hiz) : 0);
            double s = gx * gx + gy * gy + gz * gz;
            if (s > NormalSqLo && s < NormalSqHi
                && !double.IsNaN(lox) && !double.IsNaN(loy) && !double.IsNaN(loz)
                && !double.IsNaN(p.x) && !double.IsNaN(p.y) && !double.IsNaN(p.z))
                return s * (1.0 - 1e-15);
            return 0;
        }

        static double triangle_lower_pruned(DMesh3 mesh, int tid, Vector3d c, double uLoSq)
        {
            Triangle3d tri = new Triangle3d();
            mesh.GetTriVertices(tid, ref tri.V0, ref tri.V1, ref tri.V2);
            if (tri_aabb_lower_sq(tri.V0, tri.V1, tri.V2, c) >= uLoSq)
                return double.PositiveInfinity;
            return triangle_lower_tri(ref tri, c);
        }

        // lower bound of the distance from c to the triangle: min over its corners x of w . (c - x), divided by |w| (MO-2 in bounds.py)
        internal static double triangle_lower(DMesh3 mesh, int tid, Vector3d c)
        {
            Triangle3d tri = new Triangle3d();
            mesh.GetTriVertices(tid, ref tri.V0, ref tri.V1, ref tri.V2);
            return triangle_lower_tri(ref tri, c);
        }

        static double triangle_lower_tri(ref Triangle3d tri, Vector3d c)
        {
            Vector3d q, bary;
            DistPoint3Triangle3.DistanceSqr(ref c, ref tri, out q, out bary);
            double wx = c.x - q.x, wy = c.y - q.y, wz = c.z - q.z;
            double w2 = wx * wx + wy * wy + wz * wz;
            if (w2 > NormalSqLo && w2 < NormalSqHi) {
                double awx = Math.Abs(wx), awy = Math.Abs(wy), awz = Math.Abs(wz);
                double minNum = double.PositiveInfinity;
                for (int i = 0; i < 3; ++i) {
                    Vector3d x = tri[i];
                    double dx = c.x - x.x, dy = c.y - x.y, dz = c.z - x.z;
                    double dot = wx * dx + wy * dy + wz * dz;
                    double absDot = awx * Math.Abs(dx) + awy * Math.Abs(dy) + awz * Math.Abs(dz);
                    double lo = dot - 1e-15 * absDot;
                    // Also routes legitimately negative/zero support dots to the interval path (rare for nearest/near triangles), which clamps to 0.
                    if (!(lo > NormalSqLo && lo < NormalSqHi)) { minNum = 0; break; }
                    if (lo < minNum) minNum = lo;
                }
                if (minNum > NormalSqLo && minNum < NormalSqHi) {
                    double d = minNum / Math.Sqrt(w2);
                    if (d > NormalSqLo && d < NormalSqHi)
                        return d * (1.0 - 1e-15);
                }
            }
            return triangle_lower_interval(ref tri, c, new Vector3d(wx, wy, wz));
        }

        static double triangle_lower_interval(ref Triangle3d tri, Vector3d c, Vector3d w)
        {
            if (!(w.LengthSquared > 0)) return 0;
            ExactInterval wx = ExactInterval.Of(w.x), wy = ExactInterval.Of(w.y), wz = ExactInterval.Of(w.z);
            double num = double.PositiveInfinity;
            for (int i = 0; i < 3; ++i) {
                Vector3d x = tri[i];
                ExactInterval dot = wx * (ExactInterval.Of(c.x) - ExactInterval.Of(x.x)) + wy * (ExactInterval.Of(c.y) - ExactInterval.Of(x.y))
                    + wz * (ExactInterval.Of(c.z) - ExactInterval.Of(x.z));
                num = Math.Min(num, dot.Lo);
            }
            if (!(num > 0)) return 0;
            double norm = sqrt_up((ExactInterval.Square(wx) + ExactInterval.Square(wy) + ExactInterval.Square(wz)).Hi);
            if (!(norm > 0) || double.IsInfinity(norm)) return 0;
            return Math.Max(0, ExactInterval.Down(num / norm));
        }

        // floor(log2 x) for a positive normal double
        static int Exponent(double x)
        {
            long bits = BitConverter.DoubleToInt64Bits(x);
            return (int)((bits >> 52) & 0x7FF) - 1023;
        }

        // The check for missing surface steps along the triangle normals, so they have to point out of the solid. The distance and its side (ray parity) do not use the
        // winding, so a closed input with some triangles wound the other way was accepted as it was: the check looked for their part of the offset surface on the wrong
        // side and reported a lost plate as complete and certified (#3930). Such an input is offset as this copy (same ids): each edge-connected piece wound alike and
        // turned by the parity beside its largest triangles. Consistently wound input is returned as it is.
        internal static DMesh3 wound_outward(DMesh3 input, DMeshAABBTree3 tree)
        {
            if (ExactMeshBoolean.IsWindingClosed(input)) return input;
            var mesh = new DMesh3(input, false, MeshComponents.None);
            var seen = new bool[mesh.MaxTriangleID];
            var piece = new List<int>();
            foreach (int first in mesh.TriangleIndices()) {
                if (seen[first]) continue;
                piece.Clear(); piece.Add(first); seen[first] = true;
                for (int i = 0; i < piece.Count; ++i) {
                    int t = piece[i];
                    Index3i edges = mesh.GetTriEdges(t);
                    for (int j = 0; j < 3; ++j) {
                        Index2i et = mesh.GetEdgeT(edges[j]), ev = mesh.GetEdgeV(edges[j]);
                        int other = et.a == t ? et.b : et.a;
                        if (other == DMesh3.InvalidID || seen[other]) continue;
                        // (the two triangles of an edge are wound alike if they run through it in opposite directions)
                        Index3i mine = mesh.GetTriangle(t), theirs = mesh.GetTriangle(other);
                        if ((IndexUtil.find_tri_ordered_edge(ev.a, ev.b, mine) >= 0) == (IndexUtil.find_tri_ordered_edge(ev.a, ev.b, theirs) >= 0))
                            mesh.ReverseTriOrientation(other);
                        seen[other] = true; piece.Add(other);
                    }
                }
                if (faces_inward(mesh, tree, piece))
                    foreach (int t in piece) mesh.ReverseTriOrientation(t);
            }
            return mesh;
        }

        const int SideVotes = 9;

        // the parity on both sides of the largest triangles of a piece; a triangle with the same parity on both (it lies on another one) has no vote
        static bool faces_inward(DMesh3 mesh, DMeshAABBTree3 tree, List<int> piece)
        {
            int inward = 0, votes = 0;
            foreach (int t in piece.OrderByDescending(t => mesh.GetTriArea(t)).ThenBy(t => t)) {
                Vector3d n = mesh.GetTriNormal(t), c = mesh.GetTriCentroid(t);
                if (!(n.LengthSquared > 0.5)) continue;
                bool ahead = tree.IsInside(c + side_step(mesh, tree, t, c, n) * n), behind = tree.IsInside(c - side_step(mesh, tree, t, c, -n) * n);
                if (ahead == behind) continue;
                if (ahead) ++inward;
                if (++votes == SideVotes) break;
            }
            return 2 * inward > votes;
        }

        // how far from triangle t to ask in direction n: SideStep, but not over the next surface, across a gap or a wall that is thinner
        static double side_step(DMesh3 mesh, DMeshAABBTree3 tree, int t, Vector3d c, Vector3d n)
        {
            var ray = new Ray3d(c, n, true);
            var hits = new List<int>();
            tree.FindAllHitTriangles(ray, hits, 2 * SideStep);
            double step = SideStep;
            foreach (int hit in hits) {
                if (hit == t) continue;
                double half = 0.5 * MeshQueries.TriangleIntersection(mesh, hit, ray).RayParameter;
                if (half > SideFloor && half < step) step = half;       // (nearer: another triangle in the same place, up to rounding)
            }
            return step;
        }

        const double SideFloor = 2e-15;
        const double SideStep = 1e-7;      // (in units of the scaled input, whose extent is in [1, 2))

        // more than half of the area of mesh runs the other way in wound (the same mesh with some triangles reversed)
        static bool mostly_turned(DMesh3 mesh, DMesh3 wound)
        {
            double turned = 0, all = 0;
            foreach (int t in mesh.TriangleIndices()) {
                double area = mesh.GetTriArea(t);
                all += area;
                if (mesh.GetTriNormal(t).Dot(wound.GetTriNormal(t)) < 0) turned += area;
            }
            return 2 * turned > all;
        }

        // #1832: true if the winding number of the closed, positively oriented mesh may be outside {0, 1} somewhere (then the
        // parity sign of the field is not the solid). Decided exactly, and only where it can be:
        //  - one component without exact self-intersections is a simple closed surface: with a positive volume its winding is 0
        //    and 1 (a component is edge-connected: parts joined at a bowtie vertex are two components);
        //  - several components, none intersecting another or itself, each with a positive volume and none whose box contains
        //    another's: no shell can lie in another, so the winding is 0 and 1 too (separate parts, eg a lattice's pieces);
        //  - otherwise (self-intersections, which include contacts, or a component inside out or possibly nested) the one-mesh
        //    arrangement of ExactMeshBoolean classifies the winding on both sides of every piece, with the orientation of each
        //    component taken by area majority (as Resolve; a closed mesh with a flipped triangle is not refused before the
        //    classification) and without rounding (only the classification is read).
        // Refused: only a winding outside {0, 1} that the classification found, or a component that is not closed in the winding
        // sense even after the orientation by area majority (OpenInput: a non-orientable closed surface, which cannot be embedded,
        // so it is no solid's boundary). Undecided, the input is used as before: an exception of the arrangement (its internal
        // invariants, eg "no non-degenerate ray found") proves nothing about the input. The other statuses that stop before the
        // classification cannot occur here: InvalidInput (MeshOffset refused null, empty and non-finite input before), Refuse-mode
        // InconsistentOrientation (AreaMajority), BudgetExceeded (MaxPieces 0), the sheet refusals (no roles), Cancelled (no token)
        /// <summary> (tests) skip the #1832 check on this thread: the path before it, to compare both in one process </summary>
        [ThreadStatic] internal static bool SkipOverlapCheckForTests;

        internal static bool OverlapsItself(DMesh3 mesh)
        {
            if (MeshRepairMetrics.HasSelfIntersections(mesh) == false) {
                var components = new MeshConnectedComponents(mesh);
                components.FindConnectedT();
                if (components.Count <= 1)
                    return false;
                var boxes = new List<AxisAlignedBox3d>(components.Count);
                bool allPositive = true;
                foreach (var c in components.Components) {
                    var box = AxisAlignedBox3d.Empty;
                    foreach (int t in c.Indices) {
                        Index3i tv = mesh.GetTriangle(t);
                        box.Contain(mesh.GetVertex(tv.a)); box.Contain(mesh.GetVertex(tv.b)); box.Contain(mesh.GetVertex(tv.c));
                    }
                    boxes.Add(box);
                    if (!(MeshMeasurements.VolumeArea(mesh, c.Indices, mesh.GetVertex).x > 0))
                        allPositive = false;
                }
                if (allPositive && no_box_contains_another(boxes))
                    return false;
            }
            try {
                var arrangement = new ExactMeshBoolean(new[] { mesh }, ExactMeshBoolean.Operations.Union) { ReadOneSide = false, RefuseInsideOutInputs = false,
                    Orientation = ExactMeshBoolean.OrientationModes.AreaMajority,
                    SafeRounding = false
                };
                arrangement.Compute();
                bool[] outside = arrangement.WindingOutsideZeroOneOfInput;
                if (outside != null && outside.Length > 0)
                    return outside[0];
                return arrangement.Status == ExactMeshBoolean.BooleanStatus.OpenInput;
            } catch (InvalidOperationException) {
                return false;
            }
        }

        // true if no box contains another (closed containment: equal boxes contain each other). Sorted by volume, a box can only
        // contain one before it
        static bool no_box_contains_another(List<AxisAlignedBox3d> boxes)
        {
            var order = Enumerable.Range(0, boxes.Count).OrderByDescending(k => boxes[k].Volume).ThenBy(k => k).ToArray();
            for (int a = 0; a < order.Length; ++a) {
                AxisAlignedBox3d inner = boxes[order[a]];
                for (int b = 0; b < a; ++b)
                    if (boxes[order[b]].Contains(inner))
                        return false;
            }
            return true;
        }

        // 2^k for |k| <= 1022
        static double Pow2(int k)
        {
            return BitConverter.Int64BitsToDouble((long)(k + 1023) << 52);
        }
    }
}
