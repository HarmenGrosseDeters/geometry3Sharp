using System;
using System.Collections.Generic;
using System.Collections;
using System.Diagnostics;


namespace g3 {
	
	/// <summary>
	/// Isotropic remeshing in place (Botsch and Kobbelt style): each BasicRemeshPass() splits edges longer than
	/// MaxEdgeLength, collapses edges shorter than MinEdgeLength, flips edges to improve vertex valence, then
	/// applies tangential-ish Laplacian smoothing and (optionally) projects the vertices onto a target surface.
	/// Call SetTargetEdgeLength() and then BasicRemeshPass() several times (typically 5-20 passes;
	/// ModifiedEdgesLastPass gives a convergence hint). There is no return value; the mesh (passed to the
	/// constructor) is modified directly, vertex and triangle ids are not preserved. A pass that would turn a closed
	/// component inside out (a target edge length far above the wall thickness) is rolled back and counted in
	/// InvertingPassesRejected (RejectInvertingPasses).
	///
	/// Important behaviour: without a projection target the smoothing shrinks and rounds the surface, so for
	/// shape-preserving remeshing call SetProjectionTarget(MeshProjectionTarget.Auto(originalMesh)). Boundary
	/// edges and vertices are split, collapsed and smoothed like interior ones unless constrained, use
	/// <see cref="MeshConstraintUtil"/> (FixAllBoundaryEdges, PreserveBoundaryLoops, PreserveBoundaryAndFeatures)
	/// or SetExternalConstraints(). **Without kept features and boundaries thin parts are eaten away from their edges**: ten Thingi10K models with
	/// walls thinner than the target edge length lost 28 to 98 % of their volume in 7 passes, also with a projection target, three of them without
	/// any defect in the result. Use PreserveBoundaryAndFeatures(remesher, 30), which kept 93 % or more, and check with
	/// <see cref="gs.RemeshLoss"/>. PreventNormalFlips is off by default. The default (buffered) parallel smoothing
	/// gives the same result as the serial one; EnableSmoothInPlace always runs on one thread.
	///
	/// See <see cref="gs.RemesherPro"/> for a faster variant (queue-based passes and a FastestRemesh/SharpEdgeReprojectionRemesh
	/// driver), <see cref="RegionRemesher"/> to remesh only part of a mesh, and <see cref="Reducer"/> for
	/// simplification to a triangle count or error (Remesher only targets edge lengths).
	///
    /// The passes do not check their result for self-intersections: with the default settings it can cross itself, and nothing
    /// reports it. Use GuardedRemesh (checks and repeats), set PreventSelfIntersections, or test the result with
    /// MeshRepairMetrics.HasSelfIntersections.
    ///
	/// Supported input range (docs/internal/QA.md 2.5a): every nonzero coordinate has a magnitude in [2^-200, 2^200]. Measured (sphere):
	/// works from 2^-250 to 2^500, the mesh turns invalid at 2^700.
	/// </summary>
	public partial class Remesher : MeshRefinerBase
    {
        IProjectionTarget target = null;

		/// <summary> allow edge flips (to improve valence; boundary edges are never flipped) </summary>
		public bool EnableFlips = true;
		/// <summary> allow collapses of edges shorter than MinEdgeLength </summary>
		public bool EnableCollapses = true;
		/// <summary> allow splits of edges longer than MaxEdgeLength </summary>
		public bool EnableSplits = true;
		/// <summary>
		/// Each pass does all splits, then all collapses, then all flips, each over all edges, as Botsch and Kobbelt's remeshing does, and a
		/// collapse that would leave an edge longer than MaxEdgeLength is refused. True by default. False: one walk over the
		/// edges that does the first of collapse, flip and split that applies to each, without that limit. A collapse to a long edge cuts across
		/// thin walls and bends, and is split again later: with separate sweeps the result has fewer self-intersections, lies closer to the input
		/// and has fewer edges that are too short after the same number of passes, and needs fewer passes.
		/// With MinTriangleQuality an edge beside a longer edge that may not be split (a coarse fixed border) is not split if that only flattens the
		/// triangle there. Also on in RegionRemesher and RemesherPro; the queued
		/// passes of RemesherPro keep one walk and take only the limit on collapses. EdgeLoopRemesher starts with false.
		/// </summary>
		public bool SeparateSweeps = true;
		/// <summary>
		/// Stay closer to the surface, so that narrow gaps stay open and thin walls keep their thickness. On by default. Smoothing (with
		/// SmoothType, not with a CustomSmoothF) moves a vertex only within its tangent plane; a collapse goes to one of the two vertices instead of
		/// the middle of the edge, and is refused if it would turn a triangle by more than 20 degrees; a flip is refused if a new triangle turns by more than 30 degrees from both old ones. A vertex
		/// on a knife edge, where two sides meet at less than about 26 degrees (the rim of a flat lens), is not smoothed and does not collapse onto a vertex beside it; one on a crease (two of its edges bend by more than 45 degrees the same way) moves only along it, and by at most a fifth of the shortest edge length asked for there per collapse (not where edges bend both ways, as at wrinkles). Needs about an eighth more triangles, as
		/// some short edges at bends stay. Also on in RegionRemesher and RemesherPro; EdgeLoopRemesher starts with false. Noise stays: smooth a noisy mesh after remeshing it, with LaplacianMeshSmoother. No guarantee: count the crossings, or measure the distance, to be sure.
		/// </summary>
		public bool KeepNarrowGaps = true;
		/// <summary>
		/// Keep the open borders of the mesh where they are: a border vertex without a constraint is not smoothed (unless by a CustomSmoothF), and a collapse keeps it before a
		/// vertex inside. On by default, also in RegionRemesher and RemesherPro. Border edges are still split and collapsed to the asked length, so a bent border is cut a little
		/// between its vertices, but not where that would run it through another piece of border (a narrow slit, a hole beside it); MeshConstraintUtil.PreserveBoundaryAndFeatures follows the old curve. Set it to false only to let a border shrink: every pass then moves it inwards.
		/// </summary>
		public bool KeepOpenBorders = true;
		/// <summary> run a smoothing pass after the edge operations of each pass </summary>
		public bool EnableSmoothing = true;

        /// <summary>
        /// Reject collapses and flips that would flip a triangle normal (see EdgeFlipTolerance), and collapses and
        /// valence flips that turn a triangle more than 70 degrees away from the triangles around the edge (see
        /// MinTriangleQuality, which includes both). Also refuses a collapse that leaves a flat triangle, and a smoothing or
        /// projection move that turns a triangle inside out. Default false
        /// </summary>
        /// <remarks>
        /// A flat triangle (quality below 1e-6) has a normal that is rounding noise: it passes a test of a triangle against itself. A
        /// smoothing or projection move is checked against the positions of its neighbours: in the buffered passes the moves are
        /// reverted per triangle in triangle order (so the result does not depend on the thread timing), a projection takes the largest
        /// of the half, quarter and eighth of its step that flips nothing, in place (EnableSmoothInPlace) a move is checked as it is
        /// made, and RemesherPro's tracked projection pass is guarded alike. A box of 12 triangles refined to 1 % of its diagonal held
        /// 944 triangles facing against the input after 11 passes (and self-intersections), none now.
        /// Not guarded: the projection of a new vertex of a split, the flips of a triangle that is flat before, and (with
        /// MinTriangleQuality) the flip for a poor triangle, which is tested against the better of the two old triangles only. On curved coarse
        /// inputs (a sphere of 96 triangles, a cylinder) a few triangles can still face against the input during the refinement (up to
        /// 25 of some thousand triangles in the cases measured).
        /// </remarks>
        public bool PreventNormalFlips = false;

        /// <summary>
        /// Area floor, relative to the squared diagonal of the bounds of the mesh at the start of each pass (default 0 = off; 1e-12 is the "degenerate
        /// triangles" threshold of MeshRobustRepair.NotCleanReason). An edge flip that would make a triangle below the floor
        /// and smaller than the smaller triangle of the pair it replaces is refused, and so is a collapse (with PreventNormalFlips or
        /// MinTriangleQuality) by the same rule as Reducer.MinCollapseTriangleAreaRelative. A quality ratio is scale free and does not see a
        /// small well-shaped triangle in a cluster of nearly coincident vertices; the area does.
        /// </summary>
        internal double MinTriangleAreaRelative = 0;

		/// <summary> edges shorter than this are collapsed. Usually set with SetTargetEdgeLength() </summary>
		public double MinEdgeLength = 0.001f;
		/// <summary> edges longer than this are split. Usually set with SetTargetEdgeLength() </summary>
		public double MaxEdgeLength = 0.1f;

        /// <summary>
        /// Quality safeguards, default 0.2 (DefaultMinTriangleQuality; 0 = off, the 1.0.324 behaviour, which left
        /// degenerate triangles in 75 % of 200 Thingi10K results; `g3cli remesh` always used 0.2, chosen with the
        /// fidelity measures of benchmarks/RemeshQualityBenchmark). If &gt; 0 (eg 0.2), with quality
        /// 4*sqrt(3)*area / sum of squared edge lengths (1 equilateral, 0 degenerate):
        ///  - vertices on constraint curves are smoothed along their curve (towards their two neighbours across edges
        ///    constrained to the same target; junctions and curve ends stay) instead of with the surface smoothing,
        ///    so the projection onto the curve keeps them in place along it (otherwise they could land on another part
        ///    of the curve, on a corner or on an edge);
        ///  - a smoothing move is rejected if it flips an incident (not flat) triangle, or leaves one below this
        ///    quality and worse than before; a projection move that would flip one is shortened to a half, quarter or
        ///    eighth step, or rejected (the next pass gets closer);
        ///  - the buffered smoothing and projection passes revert the moves of every triangle the moves together
        ///    would still flip; the projection pass is then buffered too, so the result does not depend on the order
        ///    or thread timing (not with EnableSmoothInPlace, whose result depends on the order of the vertices);
        ///  - an edge whose triangle pair contains a triangle below this quality is flipped if that at least doubles
        ///    the pair's minimum quality and keeps the orientation;
        ///  - an edge with a flat neighbouring triangle (its opposite vertex on the edge) is not split, which would
        ///    put the new vertex onto that vertex;
        ///  - collapses and flips that would flip a triangle normal are rejected (as with PreventNormalFlips);
        ///  - and the collapses and valence flips that turn a triangle away from the surface around the edge (as with
        ///    PreventNormalFlips; not the flips for a degenerate or poor triangle, and not a collapse with more than 128
        ///    triangles around its edge): a new
        ///    triangle more than 70 degrees from the summed normals of the triangles around the edge's two vertices
        ///    (each weighted with the cosine to its old normal, 0 if it faces against it), and farther from them than
        ///    before. The flip test compares a triangle with
        ///    its own old normal only, and thin triangles stand tilted to a curved surface, so their turns added up
        ///    until triangles faced into a smooth sphere. A triangle that does not turn (a collapse
        ///    along a crease) is not rejected;
        ///  - a collapse that would create a flat triangle (eg two vertices of a straight feature curve joined over
        ///    a third one on it) is rejected. Other collapses are not restricted: blocking poor but not flat results
        ///    (eg with MinCollapseTriangleQuality) keeps short edges that the splits around them multiply.
        /// Not guarded: the projection of a new vertex after a split; and folds between neighbours. The checks of a
        /// collapse or flip bound the turn of each changed triangle against the triangles around the edge (70 degrees
        /// from their summed normals, 90 from its own old normal), not the angle between two neighbours, so a collapse
        /// can still fold two adjacent triangles (normals more than 90 degrees apart), and a later projection can push
        /// the fold through: self-intersections can occur even on smooth, well-resolved inputs (a clean torus).
        /// The smoothing and projection moves compare a triangle with its own normal before the move
        /// (a turn of up to 90 degrees passes). On jittered spheres no triangle was left facing inward after a pass in
        /// 501 of 503 inputs, which is a measurement, not a guarantee. This option makes no
        /// promise of an intersection-free result; PreventSelfIntersections does. Together, on 20 Thingi10K meshes remeshed with
        /// creases kept, 28% of the poor (q &lt; 0.1) and 13% of the flat (q &lt; 1e-3) triangles and 16% of the
        /// self-intersecting pairs remain (benchmarks/RemeshQualityBenchmark). RemesherPro queues the edges of a
        /// vertex whose move was rejected. With a target edge length far above the wall thickness the result is
        /// undefined with and without this option: the walls are folded through each other (self-intersections);
        /// passes that turn a closed component inside out are rolled back (RejectInvertingPasses).
        /// </summary>
        public double MinTriangleQuality = DefaultMinTriangleQuality;

        /// <summary> The default of MinTriangleQuality (with 0, 75 % of 200 Thingi10K results had degenerate triangles, with 0.2 none; about 1.6x the time). Upstream 1.0.324 had 0. </summary>
        public const double DefaultMinTriangleQuality = 0.2;

        /// <summary>
        /// Roll back a pass (BasicRemeshPass, RemesherPro.RemeshIteration) that turns a closed component of the mesh
        /// inside out (an outer surface or a cavity): after it, the number of closed components with a positive or
        /// with a negative signed volume differs from before, or a component has another sign than most of its
        /// vertices had before, by vertex id (a volume within 1e-9 area^1.5 of zero counts as neither, so a component flattened to
        /// zero volume is rolled back too). This happens when the target edge length
        /// is far above the wall thickness (the walls are folded through each other), with or without
        /// MinTriangleQuality. The mesh and the constraints are restored to their state before the pass. If the mesh has other parts, the pass is
        /// then repeated with the components that turned kept as they are, also in the next passes (InvertingPartsHeld), so one small part does
        /// not stop the remeshing of the others. Else InvertingPassesRejected is incremented; the next pass starts from there again (and is usually rolled back
        /// too, so the result stays at the last pass that kept the orientation). Costs a copy of the mesh and the
        /// constraints per pass if the mesh has a closed component. In
        /// RemesherPro.FastestRemesh a rolled-back last iteration leaves the state after an iteration without
        /// projection. Not guarded: the other passes (FullSmoothPass, FullProjectionPass,
        /// RemesherPro.FastSplitIteration, TrackedFaceProjectionPass) and a cancelled pass. The ids of the vertices that a
        /// collapse of the pass removed do not vote, since the mesh can reuse them for new vertices of another component;
        /// a subclass that collapses edges itself (an override of ProcessEdge calling DMesh3.CollapseEdge) is not tracked, so
        /// its reused ids still vote with their old sign. Default true (false in EdgeLoopRemesher).
        /// </summary>
        internal bool RejectInvertingPasses = true;

        /// <summary>
        /// status: the number of passes rolled back by RejectInvertingPasses so far and not repeated without the parts that turned (InvertingPartsHeld). With GuardedRemesh also those undone because a self-intersection was
        /// left or a part had passed through another one
        /// </summary>
        public int InvertingPassesRejected = 0;

        /// <summary>
        /// Opt-in (default false): reject the edge operations and vertex moves that would make a triangle intersect
        /// another one (exactly, ExactTriangleIntersection.IntersectsBeyondShared, the test of
        /// MeshRepairMetrics.SelfIntersections): a collapse, flip or split whose new triangles intersect a triangle
        /// outside the changed ones (or each other; a split too: its rounded midpoint is not exactly on the edge, and
        /// a pair that shared a vertex before need not share one after), the projection of a vertex created by a split
        /// onto its constraint curve (it stays at the edge midpoint), and in the buffered smoothing and projection
        /// passes (also RemesherPro's tracked and face-aligned passes) the moves of every triangle pair that
        /// intersects after the pass (reverted until no pair with a moved vertex intersects, and with
        /// MinTriangleQuality until no triangle at a reverted vertex flips; the first round in parallel when the pass
        /// is, each round as a set, so the result does not depend on the thread timing). The inline projection of a
        /// collapse or smoothing move is part of the checked position. Triangles kept in a hash grid that is rebuilt
        /// when the mesh was changed outside the remesher. A vertex whose projection (AfterRefinement) is refused goes back to its position
        /// before the smoothing, so thin double sheets do not drift inwards. A mesh without self-intersections stays without them;
        /// intersections the mesh already has are not removed, and the operations and moves near them are blocked.
        /// Collapses and flips that would leave a separate part of the mesh (a small hollow space, a loose shell) on the other side of the surface are refused
        /// too, and moves of smoothing and projection that would are taken back. Parts that cross the surface already are not judged.
        /// Not guarded: EnableSmoothInPlace, and in RegionRemesher the rest of the base mesh (only the region is
        /// checked). The first round of the move check finds candidates with DMeshAABBTree3, whose boxes are padded
        /// by an absolute 6e-6: for coordinates beyond about 1e10 a touching pair can be missed there (the later
        /// rounds use the exact grid boxes). Rejections are counted in SelfIntersectionsRejected. Expensive: with the g3cli remesh settings about 17x the time on Thingi10K
        /// (11.3 -> 195.7 s for 20 meshes; mostly the exact tests of neighbouring triangles), see
        /// benchmarks/RemeshQualityBenchmark, measured before TriangleTriangleFilter in front of those tests (2 to 4 times
        /// faster on flat and axis-flat meshes, same results: benchmarks/SelfIntersectionBenchmark). Thin walls far below the edge length stay intersection-free but end
        /// far from the input (the folds are blocked, not avoided).
        /// </summary>
        public bool PreventSelfIntersections = false;

        /// <summary> The MinTriangleQuality that ApplySafePreset sets. </summary>
        public const double SafePresetMinTriangleQuality = 0.2;

        /// <summary>
        /// Opt-in "safe" preset: sets MinTriangleQuality to
        /// SafePresetMinTriangleQuality (0.2) and PreventSelfIntersections to true, nothing else. Call it before the
        /// passes; a later assignment of either option overrides it. The measured combination of
        /// docs/perf/REMESHER_PHASE2_MEASURED.md (20 Thingi10K meshes, the g3cli remesh settings: 20 passes,
        /// smoothing 0.5, projection, 30 degree creases): the only combination of the two options with no new
        /// self-intersecting pair and few flat triangles (PreventSelfIntersections alone also adds no pair, but leaves 7 times as many
        /// flat triangles and costs 42 times the default; the default left 19768 pairs, the preset 1108, all of them
        /// inherited from 5 inputs that already had pairs: intersections of the input are not removed, see
        /// PreventSelfIntersections), at about 19 times the time of the default (4.3 s -> 82.8 s; about 12 times on
        /// simple primitives; PreventSelfIntersections alone 42 times). Folded thin walls stay unfolded but end far
        /// from the input (see PreventSelfIntersections); the sizing (TargetEdgeLengthF) keeps them. Works for
        /// RemesherPro too (inherited; not measured there).
        /// </summary>
        public void ApplySafePreset()
        {
            MinTriangleQuality = SafePresetMinTriangleQuality;
            PreventSelfIntersections = true;
        }

        /// <summary>
        /// Opt-in local sizing (default null): the target edge length at a point (eg the midpoint of an edge). An edge
        /// is split if it is longer than 1.33 times the target at its midpoint and collapsed if shorter than 0.66 times
        /// it, as SetTargetEdgeLength does globally; the field is capped by MinEdgeLength / MaxEdgeLength, so it can only
        /// make edges shorter than the global target (eg below the local wall thickness: RemeshSizing.FromWallThickness).
        /// A non-finite or non-positive value means the global target. RemesherPro queues edges by these local lengths
        /// too; its tracked passes call the field in parallel, so it must be thread-safe (RemeshSizing's fields are).
        /// Called about once per edge and pass, where its value can decide something (and per queued edge in RemesherPro): its cost adds to every pass.
        /// It must give the same value for the same point during a pass.
        /// </summary>
        public Func<Vector3d, double> TargetEdgeLengthF = null;

        // the collapse and split lengths of edge [vA,vB]: the global ones, or the field at its midpoint (capped by them)
        protected void local_edge_lengths(ref Vector3d vA, ref Vector3d vB, out double minLen, out double maxLen)
        {
            minLen = MinEdgeLength; maxLen = MaxEdgeLength;
            if (TargetEdgeLengthF == null)
                return;
            cap_by_field(TargetEdgeLengthF(0.5 * (vA + vB)), ref minLen, ref maxLen);
        }

        /// <summary> status: edge operations and vertex moves rejected by PreventSelfIntersections so far </summary>
        public int SelfIntersectionsRejected = 0;

        /// <summary>
        /// status: the exact triangle pair tests the edge operations (collapse, flip, split) made for PreventSelfIntersections so far.
        /// A deterministic measure of the work of the guard (the same on every run and thread count: the edge operations are
        /// serial; the guarded smoothing and projection moves are not counted, they took about 40 % of the extra time of the guard on Thingi10K).
        /// GuardedRemesh uses it as a budget.
        /// </summary>
        public long GuardWork { get; private set; }

        /// <summary>
        /// Opt-in band (default 0 = off, docs/internal/design/CERTIFIED_REMESHING.md section 10): if positive, every triangle a
        /// collapse, flip or split creates, and every triangle a smoothing or projection move changes, must lie within
        /// MaxDeviation of the deviation reference (TriangleDeviationBounds.IsWithin, as Reducer.MaxDeviation; floating
        /// point, no explicit rounding term), else the operation is refused (a split's new vertex stays at the edge
        /// midpoint, a move is reverted). Triangles the remesher does not touch are the reference's own (with the default
        /// reference), so the result is within MaxDeviation of it (one-sided: mesh to reference; a feature thinner than
        /// the band can still be cut off). The reference is the mesh at the first pass with MaxDeviation set, or the one
        /// given to SetDeviationReference. Refusals are counted in DeviationRejected. With MaxDeviation set, smoothing and
        /// projection are buffered (EnableSmoothInPlace is ignored) so that every move is checked; not guarded: vertex moves
        /// made outside ProcessEdge and ApplyVertexBuffer (eg by a subclass; RemesherPro's passes go through both).
        /// Cost: about 8.4 times the time of MinTriangleQuality alone at a band of 0.5 % of the diagonal (20 Thingi10K meshes,
        /// benchmarks/RemeshQualityBenchmark). RemeshCertificate checks a result afterwards, both ways.
        /// </summary>
        public double MaxDeviation = 0;

        /// <summary> status: edge operations and vertex moves refused by MaxDeviation so far </summary>
        public int DeviationRejected = 0;

	}







}
