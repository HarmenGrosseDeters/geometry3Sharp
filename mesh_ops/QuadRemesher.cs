// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using g3.CoreMathPort;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using System.Collections.Generic;
using System.Diagnostics.CodeAnalysis;
using g3;

// QuadRemesher: this file holds the options, results, Compute() and the stages. Further parts:
//   QuadRemesher.Retries.cs: checks of an open or refused result and the retries on refined or remeshed copies
//   QuadRemesher.SurfaceRepair.cs: repair of faces that leave the surface or cross each other
//   QuadRemesher.Extraction.cs: the extraction graph, crease index, clean-up and face building
namespace gs
{
    /// <summary> Result of QuadRemesher.Compute(). </summary>
    [Experimental("G3EXP004")]
    public enum QuadRemeshStatus
    {
        Success = 0,
        /// <summary>
        /// no mesh, a TargetEdgeLength that is not positive and finite, invalid CreaseAngleDegrees, an invalid option (MaxFaceSides below 3,
        /// Sweeps negative, MiddleRegularization below 1e-6 or NaN, MismatchLimit or CollapseLength negative or NaN, SizeAdaptationMinGain NaN),
        /// a Field of a mesh with other vertex ids or triangles, or incompatible options; Error names the cause
        /// </summary>
        InvalidInput = 1,
        /// <summary> the cross field failed (see FieldStatus: InvalidMesh, NotManifold, SolverFailed, InvalidInput), or a given Field was not computed successfully (FieldStatus is its Status, NotComputed if Compute() was not called) </summary>
        FieldFailed = 2,
        /// <summary> the position field failed </summary>
        PositionFieldFailed = 3,
        /// <summary>
        /// the extraction found no face (the target edge length is far above or far below the size of the mesh edges), or the input is
        /// closed and the extracted faces do not close up (a face was dropped; Result is then the open mesh, for diagnosis, and Error says so), or
        /// the extracted faces cover less than QuadRemesher.MinOpenCoverage of the input's total area (an open input, #2063; a closed one, #2227,
        /// eg with whole components missing; Result is then those faces, for diagnosis, and Error says so), or the input is closed and the closed
        /// result does not match the input's Euler characteristic or connected-component count (Result is then those faces, and Error says so)
        /// </summary>
        NoFaces = 4,
        /// <summary> Compute() has not run (the initial value; also left by a Compute() that threw) </summary>
        NotComputed = 5,
        /// <summary>
        /// the result has folded faces or is inside out (by default, QuadRemesher.ResultCheck = RefuseFolded, for a closed input); with ResultCheck = Refuse also: it has degenerate faces, lies farther
        /// than MaxResultDistance from the input or could not be checked (Result is that mesh, FoldedFaces and ResultDistance are its measures, and Error says what)
        /// </summary>
        NotClean = 6,
        /// <summary>Computation was cancelled via <see cref="QuadRemesher.Cancellation"/>.</summary>
        Cancelled = 7
    }

    /// <summary> QuadRemesher.ResultCheck: whether the result is checked for folded faces and for its distance to the input (PolyRemeshCheck). </summary>
    [Experimental("G3EXP004")]
    public enum QuadResultCheckMode
    {
        /// <summary> no check </summary>
        Off = 0,
        /// <summary> FoldedFaces, ResultDistance and NotCleanReason are set; nothing is refused, and with RetryNotClean off Status and Result are as without the check (with it on, the default, a finer run can replace an unclean Result; a MaxResultDistance that is not positive is InvalidInput) </summary>
        Report = 1,
        /// <summary> as Report, and a result that is not clean gives the status NotClean </summary>
        Refuse = 2,
        /// <summary>
        /// as Report, and the result of a closed input with folded faces, or inside out, gives the status NotClean; degenerate faces and a distance above MaxResultDistance are only reported (default).
        /// The result of an open input, or of a run with ClosedOutputGuard off, is only reported
        /// </summary>
        RefuseFolded = 3
    }

    /// <summary> QuadRemesher.SizeAdaptation: what the position field may vary to close up the lattice on a curved surface (IntegrableFrames). </summary>
    [Experimental("G3EXP004")]
    public enum SizeAdaptationMode
    {
        /// <summary> uniform spacing along the cross field (the default; the output of the stage 2 method) </summary>
        Off = 0,
        /// <summary> a smooth size field: the spacing varies by a factor of about 2 across a sphere </summary>
        Scale = 1,
        /// <summary> the size field and a rotation of the field of up to some 10 degrees (fewest irregular vertices on closed smooth shapes) </summary>
        ScaleAndRotation = 2
    }

    /// <summary> Result of the pure-quad attempt of QuadRemesher (PureQuads): the first check that failed, see PureQuads </summary>
    [Experimental("G3EXP004")]
    public enum PureQuadStatus
    {
        /// <summary> PureQuads is false (or Compute() failed before the attempt) </summary>
        NotRequested = 0,
        /// <summary> every check passed: Result is the mesh of quads only </summary>
        Success = 1,
        /// <summary> the repaired integer map still has triangles of negative orientation (InvertedTriangles, exact integer determinant) </summary>
        OrientationFolds = 2,
        /// <summary> the extracted faces include a quad that faces away from the surface (FlippedQuads) </summary>
        FlippedFaces = 3,
        /// <summary> the extracted mesh is not a manifold of quads only (an unpaired triangle, a face that is not a quad, a non-manifold edge or vertex) </summary>
        NotManifold = 4,
        /// <summary> the flow of the integer corrections could not be completed, the lattice offsets are out of range, or the mesh has a boundary (open meshes are not supported by the pure-quad attempt) </summary>
        FlowInfeasible = 5,
        /// <summary> the repair used up a deterministic budget (the decisions, attempts or rounds of the SAT, the edge splits) before the map was free of folds </summary>
        BudgetExceeded = 6
    }

    /// <summary>
    /// Quad-dominant remeshing by an instant field-aligned mesh: the cross field (CrossField, Knöppel et al. 2013), the position
    /// field (PositionField, Jakob et al. 2015) and the extraction of the polygon mesh from the integer lattice offsets with a
    /// cleanup, after the same paper (written from the paper; docs/internal/design/QUAD_REMESHING.md stage 2). Mostly quads with a few
    /// triangles, pentagons and hexagons near the singularities.
    ///
    /// The extraction: two neighbouring vertices whose lattice points are the same are merged (union-find over the edges of the
    /// mesh), neighbours with lattice points one step apart become an edge of the polygon graph, and the faces are traced in the
    /// tangent planes. See Cleanup for the repairs that follow.
    ///
    /// Coarse input: the extraction needs mesh edges well below TargetEdgeLength. When Field and Frames are both null, a closed input
    /// whose run gives no face or a result with a boundary (eg the long triangles of a cap fan or of a Boolean result) is run once more on a copy
    /// refined by midpoint splits to edges of at most half the target. A supplied Field or Frames belongs to the input mesh and prevents the retry.
    /// If that run reports NoFaces on a closed input, use a finer mesh or leave both Field and Frames null to allow the retry. A closed input
    /// whose result still has a boundary reports NoFaces, and so does one whose closed result covers less than MinOpenCoverage of its area
    /// or does not match the input's Euler characteristic or connected-component count. So Success on a closed input means a closed result
    /// over at least half of it with the input's Euler characteristic and connected-component count.
    /// An open input whose run gives no face, or faces that cover less than 0.9 of a component of it, is run once more
    /// the same way (the run that covers more is kept); if the faces cover less than MinOpenCoverage of its total area, the status is NoFaces.
    /// So Success on an open input means faces over at least half of it (a small component may stay uncovered). An
    /// input whose first run is closed, and an open input whose first run covers it, are not refined (the same result bit for bit as before).
    ///
    /// Input: a manifold triangle mesh (open boundaries — and, when PreserveCreases is true, sharp interior creases above
    /// CreaseAngleDegrees — are lattice constraints, see PositionField) and TargetEdgeLength, the edge length of the quads.
    /// Field: a CrossField of the mesh that was computed successfully; if null, one is computed with CurvatureAlignment,
    /// AlignCreases (or PreserveCreases, which implies it) and CreaseAngleDegrees (default: the smoothest field). The mesh is not
    /// modified. Result: a DPolyMesh (outward as the input's orientation; vertices are on the tangent planes of the input, not
    /// projected). Deterministic: the same input gives the same output bit for bit, serial or parallel; power of two scalings of
    /// the mesh and of TargetEdgeLength give the same polygon mesh up to the scaling. Compute() can be called again.
    ///
    /// Pure quads (opt-in, PureQuads = true): after the extraction the integer offsets of the position field are repaired (a flow
    /// for the regularity, subdivision, local SAT; QuadFlowRepair, QUAD_REMESHING.md stage 3B) and a mesh of quads only is
    /// extracted. If a check fails, the repair is tried once more with the fixed variables of the flow freed (the edges whose cycle
    /// has a holonomy take the value of a relaxation first; QUAD_REMESHING.md 4.4d). A pure-quad mesh is used only if every check
    /// passes; otherwise Result is the quad-dominant mesh of stage 2 and PureQuadStatus says which check of the first attempt failed
    /// (never silent).
    /// </summary>
    [Experimental("G3EXP004")]
    public partial class QuadRemesher
    {
        public DMesh3 Mesh;
        /// <summary>
        /// optional: a computed cross field of Mesh or of a copy of it. One that was not computed successfully is FieldFailed; one whose mesh
        /// has other vertex ids or other triangles (ids and vertex indices), or no mesh, is InvalidInput. The positions are not compared: a
        /// copy with moved vertices carries the field. A supplied field disables the refined-copy retry for coarse inputs.
        /// </summary>
        public CrossField Field;
        /// <summary> the edge length of the quads </summary>
        public double TargetEdgeLength = 0;
        /// <summary> Gauss-Seidel sweeps per level of the position field </summary>
        public int Sweeps = 20;
        /// <summary> several threads; the result is the same bit for bit. The runs of RetryNotClean are then made side by side (not with a SizeFunction), which takes up to about three times the processor time where the first of them is already clean; false: one after the other </summary>
        public bool Parallel = true;
        /// <summary>Optional progress receiver notified per remeshing stage.</summary>
        public IProgress<OperationProgress> Progress;
        /// <summary>Optional cooperative cancellation token checked between stages and inside retries.</summary>
        public CancellationToken Cancellation = default(CancellationToken);
        internal StageProgressReporter progressReporter;
        /// <summary> faces with more sides are not part of the result (a hole, normally none) </summary>
        public int MaxFaceSides = 6;
        /// <summary> the repairs after the extraction (collapse of short edges, valence 2 vertices, dangling edges) </summary>
        public bool Cleanup = true;
        /// <summary> edges whose lattice points do not agree (the two roundings are further apart than this, in units of the edge length) do not vote </summary>
        public double MismatchLimit = 0.5;
        /// <summary> see PositionField.MiddleRegularization </summary>
        public double MiddleRegularization = 0.05;
        /// <summary> see PositionField.CornerAngleDegrees: a boundary vertex where the boundary turns by more than this angle (degrees, 0..180) is pinned as a lattice point; with PreserveCreases it also classifies the crease corners (a crease vertex where the crease turns by more than this angle is a fixed lattice point) </summary>
        public double CornerAngleDegrees = 30;
        /// <summary> see CrossField.CurvatureAlignment (used when Field is null; ignored when a pre-computed Field is supplied, but its value is always validated: non-negative and finite, else InvalidInput): 0 gives the smoothest field, about 1 follows principal curvature directions where the surface is anisotropic </summary>
        public double CurvatureAlignment = 0;
        /// <summary> see CrossField.AlignCreases (used when Field is null): align a cross direction with crease edges whose dihedral angle exceeds CreaseAngleDegrees. PreserveCreases implies it: with PreserveCreases = true and a null Field the computed field aligns creases whatever this flag says </summary>
        public bool AlignCreases = false;
        /// <summary>
        /// optional (default false: bit-identical to without this option): preserve sharp creases (dihedral angle above
        /// CreaseAngleDegrees) as quad edges and corners: PositionField makes crease curves lattice lines and crease corners
        /// (turn above CornerAngleDegrees, junctions) fixed lattice points. When Field is null the cross field is computed with
        /// AlignCreases on (see AlignCreases). Not combined with PureQuads (InvalidInput: the pure-quad repair does not keep the feature curves,
        /// so a "successful" pure-quad result would silently lose the creases). After the extraction the crease vertices are moved onto the
        /// creases of the input and the corner vertices onto its corners (if within 0.25 and 0.35 edge lengths), the links along each crease
        /// join consecutive vertices only, and an edge along a curved crease whose middle is more than 0.08 edge lengths from the crease is
        /// split at the crease (at most 3 % of the faces; each split turns the two faces at it into pentagons, so up to 6 % of the faces and a
        /// result with 90 % quads keeps 84 %): the feature Hausdorff distance of the stage 4 gate depends less on the lattice spacing along a
        /// rim. Each step is kept only if it drops no more faces than the result before it. On a shape thinner than 0.25 edge
        /// lengths a vertex can snap to the crease of the other side. Not covered: a crease edge across a corner
        /// (a mesh triangle with all three edges creases, as the remesher can leave at a rim) is followed only by chance.
        /// </summary>
        public bool PreserveCreases = false;
        /// <summary>
        /// the one dihedral angle threshold (degrees, 0..180, default 30) for sharp creases: it is used by the computed cross field (when Field is null and
        /// AlignCreases or PreserveCreases is true) and by PositionField's crease constraints (when PreserveCreases is true)
        /// </summary>
        public double CreaseAngleDegrees = 30;

        /// <summary>
        /// Off (default): the quads have the edge length TargetEdgeLength everywhere. Scale or ScaleAndRotation: a size field (and a rotation
        /// of the cross field) from IntegrableFrames lets the lattice close up on curved surfaces, which halves the irregular vertices of
        /// closed smooth shapes (sphere, torus) at the price of edge lengths that vary by a factor of about 2 (docs/internal/design/QUAD_REMESHING.md
        /// 4.5). It is used only if it lowers the curl by SizeAdaptationMinGain (otherwise the result is the uniform one); on shapes with sharp
        /// features (a filleted box) and with boundaries it may not help or may worsen the counts. Default Off: the output is then bit for bit the
        /// one without the option.
        /// </summary>
        public SizeAdaptationMode SizeAdaptation = SizeAdaptationMode.Off;
        /// <summary>
        /// optional: desired local edge length in mesh units at each point (null = off; default output is bit-identical to without this option).
        /// Solved through IntegrableFrames (see IntegrableFrames.SizeFunction; compatible with RemeshSizing.FromWallThickness).
        /// Applied whenever IntegrableFrames succeeds with at least one valid sample (and SizeWeight &gt; 0), without requiring the
        /// SizeAdaptationMinGain curl reduction. When SizeAdaptation is Off, solves for spacing only (no rotation); when SizeAdaptation is
        /// ScaleAndRotation, also allows rotation. Can be combined with PureQuads (the repair uses the local spacing).
        /// Not applied (Status stays Success, SizeAdaptationApplied is false) when SizeWeight is 0, when no valid sample falls on a vertex of a usable triangle, or when
        /// IntegrableFrames finds no solution; the sample counts (including the clamped ones) are on Frames after Compute().
        /// </summary>
        public Func<Vector3d, double> SizeFunction;
        /// <summary>
        /// optional: an IntegrableFrames for its solver settings (Iterations, Damping, BoundarySpacingWeight, SizeWeight, ...); the remesher sets
        /// its Mesh, Field, TargetEdgeLength, UseRotation (from SizeAdaptation) and SizeFunction and computes it, so after Compute() it holds
        /// the spacing, the rotation and the curl. A supplied Frames instance disables the refined-copy retry for coarse inputs.
        /// </summary>
        public IntegrableFrames Frames;
        /// <summary> the size field is applied only if the curl (IntegrableFrames.CurlAfter) is at most (1 - this) times CurlBefore </summary>
        public double SizeAdaptationMinGain = 0.2;
        /// <summary> of the last Compute(): the size field was applied, the curl before and after, the solver time in seconds, the smallest and largest spacing factor </summary>
        public bool SizeAdaptationApplied;
        public double CurlBefore, CurlAfter, SizeSeconds, MinSpacing = 1, MaxSpacing = 1;

        internal int ChunkSize = 512;

        /// <summary>
        /// test hook: false gives the behaviour before #1797 and #2063 (no second run on a refined copy, a closed input whose result has a
        /// boundary and an open input whose faces cover little of it report Success; see Compute()), for the tests that compare the extraction with and without its other repairs. Of the last Compute():
        /// the number of midpoint splits of the refined copy (0: the result is the run on the input as it is)
        /// </summary>
        internal bool ClosedOutputGuard = true;
        internal int RefinementSplits;
        /// <summary> of the last Compute(): seconds of the refinement of the copy (0 without a second run) </summary>
        internal double RefinementSeconds;
        /// <summary> test hook: false switches off the fallback of a closed input whose faces do not close up (QuadHoleFill, #2338 option A) </summary>
        internal bool HoleFallback = true;
        /// <summary>
        /// test hook: false switches off the last run of a closed input, on an isotropically remeshed copy (RemeshedCopy, Compute()); true (the
        /// default) runs it only where the input, its refined copy and the hole fallback gave no closed result
        /// </summary>
        internal bool RemeshRetry = true;
        /// <summary> of the last Compute(): true if the result is the run on the remeshed copy </summary>
        internal bool RemeshedRun;

        /// <summary>
        /// Opt-in, off by default: a closed input that is still refused after the refined copy, the hole fallback and the remeshed copy is run again
        /// at a finer target, first 0.85 and then 0.7 times TargetEdgeLength (each run with its own fallbacks, no further level), and the first run that
        /// closes (closed as polygons and triangles, the input's Euler characteristic, covering MinOpenCoverage of its area) is the result, so the
        /// result then has about 1.4 to 2.1 times as many faces as TargetEdgeLength asks for; <see cref="FinerScale"/> tells which. A result that closes
        /// without it is unchanged bit for bit. On 850 closed Thingi10K models at 0.04 of the diagonal 453 close without it and 567 with it
        /// (docs/perf/QUAD_REFERENCE_THINGI10K.md). Costs up to two more runs of a refused input. Not used with a supplied Field or Frames.
        /// </summary>
        public bool RetryFinerScales = false;
        /// <summary> of the last Compute(): the factor of the target edge of the run that made the result (1: as asked; 0.85 or 0.7: a finer run of RetryFinerScales, 0.85 or 0.75: one of RetryNotClean); with <see cref="AdaptedEdgeLength"/> above 0 it is relative to that edge, not to TargetEdgeLength </summary>
        public double FinerScale { get; private set; } = 1;

        /// <summary>
        /// Opt-in, off by default: a closed input that is still refused after everything above (and RetryFinerScales, if set) is run once more at a target
        /// edge adapted to its walls: twice the area-weighted 5th percentile of the local wall thickness (MeshWallThickness, inscribed spheres), at most
        /// TargetEdgeLength and at least AdaptedEdgeFloor times the bounding box diagonal. A quad lattice cannot represent a wall thinner than a quad: 254 of the 283
        /// Thingi10K models that still failed at 0.04 of the diagonal tear at walls thinner than one edge, and the models whose walls are at least half an edge thick close
        /// in 98 % of the cases. The run is taken if it closes (closed as polygons and triangles, the input's Euler characteristic, covering MinOpenCoverage of its area);
        /// <see cref="AdaptedEdgeLength"/> is its edge. A result that closes without it is unchanged bit for bit; nothing is run if the adapted edge is within 3 % of TargetEdgeLength.
        /// The result has more faces than TargetEdgeLength asks for (median 1.4 times on the models that need it, 10 times and more for very thin walls). Costs the wall thickness
        /// of the input and one more run of a refused input. On 850 closed Thingi10K models at 0.04: 567 close with RetryFinerScales, 687 with this option as well
        /// (docs/perf/QUAD_REFERENCE_THINGI10K.md). Not used with a supplied Field or Frames.
        /// </summary>
        public bool RetryAdaptedEdge = false;
        /// <summary> the smallest edge of RetryAdaptedEdge, over the bounding box diagonal of the input (default 0.01: below it the face count explodes) </summary>
        public double AdaptedEdgeFloor = 0.01;
        /// <summary> of the last Compute(): the target edge of the run that is the result, if it is the run of RetryAdaptedEdge (in the units of the mesh); 0 if the target as asked was used </summary>
        public double AdaptedEdgeLength { get; private set; }
        /// <summary>
        /// of the last Compute(): when a closed input is refused (NoFaces or NotClean, with ClosedOutputGuard on and no supplied Field or Frames)
        /// and twice the area-weighted 5th percentile of its inscribed-sphere wall thickness is positive and at most 0.97 times TargetEdgeLength
        /// (and does not underflow to 0 in mesh units, and is strictly smaller than any length that just failed under RetryAdaptedEdge),
        /// a starting point for TargetEdgeLength (in mesh units, not re-run to verify: 3 of 10 refused Thingi10K models close at it, 5 of 10 at it
        /// or at 0.7 or 0.5 times it), and a dimensionless ratio hint is appended to Error; 0 otherwise (including every Success)
        /// </summary>
        public double SuggestedEdgeLength { get; private set; }
        /// <summary>
        /// Opt-in, off by default (#2535, track 5): a closed input that is still refused after everything above is run again with AlignCreases on, one rung of
        /// <see cref="AlignCreasesLadder"/> (the crease angle in degrees) after the other, each a whole run with its own tiers; the first rung that closes as RemeshedRefusal judges it
        /// is the result. A result that closes without this tier is unchanged bit for bit; nothing runs if AlignCreases is already on.
        /// Slow: every rung is a whole run with its own tiers (median 43 s per closed model on the benchmark corpus, up to 144 s, ABC up to 199 s), over the 20 s per input
        /// of the library rules, and there is no time budget yet.
        /// </summary>
        public bool RetryAlignCreases = false;
        /// <summary> the crease angles of RetryAlignCreases, tried in this order (default 60, 45; 75 closed none of 72 unseen failures and 1 of 163 in sample) </summary>
        public double[] AlignCreasesLadder = { 60, 45 };
        /// <summary> if set, the remeshed copy of a run with AlignCreases keeps its boundary and its sharp features (CreaseAngleDegrees); no effect without AlignCreases (default off) </summary>
        public bool FeaturePreservingRemeshedCopy = false;
        /// <summary>
        /// On by default since 2026-12-23 (#2229, owner decision; false: the results before that): the retry of a closed input on a remeshed copy first makes a copy that keeps walls thinner than the target edge length
        /// (Remesher.SeparateSweeps and KeepNarrowGaps). The plain copy eats such walls away, and quads made on it are a Success that lies too far from the input.
        /// If that run is not taken, the plain copy follows as with false. If it is taken and the end is not clean (NotCleanReason), or not of quads only with
        /// PureQuads, the whole run with false is made too: its result is taken if it is of quads only and the first one is not, or if the first one is neither clean nor a success without a fold that is nearer to the input. So no input
        /// loses its result and none becomes a success that is too far away. That needs ResultCheck: with Off nothing is measured and the first run stays. Setting this to false also switches off the crease-aligned and curvature-aligned wall-keeping copy fallbacks after an unclean result (see RetryNotClean). An input that needs no remeshed copy (and is clean) is unchanged bit for bit
        /// </summary>
        public bool RemeshedCopyKeepsWalls = true;
        /// <summary> of the last Compute(): the rung (crease angle) of RetryAlignCreases that made the result; 0 if that tier was not the result </summary>
        public double AlignCreasesRung { get; private set; }

        /// <summary> of the last Compute(): the faces the fallback made (0: it did not run or failed) </summary>
        internal int FallbackFaces;

        /// <summary> whether the fallback runs at the backstop: on an open result of a closed input, if enabled, and not after a pure-quad result
        /// (the fallback's faces are no quads, and PureQuadStatus would no longer describe Result; a pure-quad Success is closed as polygons,
        /// so only a closed quad mesh that does not triangulate closed reaches this) </summary>
        internal static bool FallbackApplies(string open, bool holeFallback, PureQuadStatus pureQuads) => open != null && holeFallback && pureQuads != PureQuadStatus.Success;

        /// <summary>
        /// Off (default): Result is the quad-dominant mesh of stage 2, bit for bit as without this option. On: the pure-quad repair
        /// runs after the stage 2 extraction; if it passes every check (in this order: the flow completes, the repair stays in its
        /// budget, no triangle of the integer map is inverted (exact), the extracted mesh is a manifold of quads only, no quad is flipped)
        /// Result is the mesh of quads only and PureQuadStatus is Success. If a check fails, the attempt is repeated once with the fixed
        /// variables of its flow freed (internal, QUAD_REMESHING.md 4.4d), and the mesh of that second attempt is used if it passes every
        /// check. If both fail, Result is the stage 2 mesh,
        /// identical to PureQuads = false, Status is still Success (a failed pure-quad attempt is not a failed remeshing) and
        /// PureQuadStatus names the first failed check of the first attempt (the counters and area ratios are the first attempt's too). Closed meshes only (a mesh with a boundary gives FlowInfeasible). The attempt succeeds on some meshes only (on shapes with long sharp
        /// features or strong curvature changes the integer map often has folds that the repair does not remove): test
        /// PureQuadStatus. Costs a few times the stage 2 time when the first attempt succeeds; an input that needs the second attempt costs
        /// about twice the attempt more (5 to 20 times the stage 2 time on the gate runs; QUAD_REMESHING.md, stage 3B and 4.4d).
        /// </summary>
        public bool PureQuads = false;
        /// <summary> the outcome of the pure-quad attempt of the last Compute(): NotRequested when PureQuads is false </summary>
        public PureQuadStatus PureQuadStatus = PureQuadStatus.NotRequested;
        /// <summary>
        /// DIAGNOSTIC ONLY, of the last Compute() with PureQuads = true (NaN otherwise, and when the attempt ended before or in the flow: an invalid input, a boundary, a failed setup, a flow without a solution): the lattice area of the integer
        /// map of the pure-quad repair over the geometric area of the input (QuadFlowRepair.AreaRatio): about 1 for a map that covers the surface once, lower for a map
        /// that lost lattice cells. It is not a fallback reason and does not change PureQuadStatus or Result; the value right after the flow is PureQuadAreaRatioAfterFlow
        /// </summary>
        public double PureQuadAreaRatio = double.NaN, PureQuadAreaRatioAfterFlow = double.NaN;
        /// <summary> the detection counters of the last pure-quad attempt: triangles of the repaired integer map with a negative determinant, and extracted quads that face away from the surface </summary>
        public int InvertedTriangles, FlippedQuads;
        /// <summary> seconds of the pure-quad attempt of the last Compute(): the offsets and the flow, then the subdivision and the local repair (the extraction is not counted here) </summary>
        public double FlowSeconds, RepairSeconds;
        /// <summary> test hook: false switches off the sign penalty of the flow cost (the plain marginal cost, which lets the sphere fold) </summary>
        internal bool SignPenalty = true;
        /// <summary> the last pure-quad attempt (profile and offsets for tests and benchmarks) </summary>
        internal QuadFlowRepair PureQuadRepair;
        /// <summary> test and benchmark hook: false skips the second pure-quad attempt (the behaviour before it existed) </summary>
        internal bool PureQuadRetry = true;
        /// <summary> of the last Compute(): the status of the first pure-quad attempt, and whether the second attempt ran (PureQuadRepair is the attempt that is reported) </summary>
        internal PureQuadStatus PureQuadFirstStatus = PureQuadStatus.NotRequested;
        internal bool PureQuadRetried;

        /// <summary> the status of the last Compute(); NotComputed before the first (it started as Success) </summary>
        public QuadRemeshStatus Status = QuadRemeshStatus.NotComputed;
        public string Error;
        /// <summary> the status of the cross field of the last Compute(); NotComputed if no field was computed or given (a run refused before it) </summary>
        public CrossFieldStatus FieldStatus = CrossFieldStatus.NotComputed;
        public DPolyMesh Result;
        /// <summary> seconds of the last Compute(): the cross field (0 if given), the position field, the extraction with its cleanup </summary>
        public double FieldSeconds, PositionSeconds, ExtractSeconds;
        /// <summary>
        /// the position field of the last Compute(). For a mesh whose longest edge is outside [1, 2) the remesher runs on a copy scaled by a
        /// power of two (see Compute()): then this field refers to that copy and is in its unit scale, not in the units of Mesh
        /// (Result is in the units of Mesh); after the refinement of a coarse closed input (see Compute()) it refers to the refined copy
        /// </summary>
        public PositionField Positions;

        /// <summary> the two-sided vertex-sampled deviation between <see cref="Result"/> (fan-triangulated) and the input <see cref="Mesh"/>, in units of <see cref="TargetEdgeLength"/>:
        /// the return value is the maximum of the distances of the result's vertices to the input and of the input's vertices to the result, <paramref name="rms"/> the larger of the two
        /// RMS values. Vertex samples only, so a lower bound of the Hausdorff distance. -1 and rms -1 without a result (Compute() not run, or no faces). A result of a crease ladder run
        /// (<see cref="AlignCreasesRung"/> above 0) has deviation in the same range as a default-path result (median 0.3 against 0.8 of the target edge on the 850 Thingi10K list), with a tail above 0.5 </summary>
        public double ResultDeviation(out double rms)
        {
            rms = -1;
            if (Result == null || Result.FaceCount == 0 || Mesh == null || !(TargetEdgeLength > 0)) return -1;
            DMesh3 rm = Result.ToDMesh3(out int[] _);
            var d1 = new MeshDeviation(rm, Mesh) { Sign = MeshDeviation.Signs.Unsigned }; d1.Compute();
            var d2 = new MeshDeviation(Mesh, rm) { Sign = MeshDeviation.Signs.Unsigned }; d2.Compute();
            rms = Math.Max(d1.VertexStatistics.RMS, d2.VertexStatistics.RMS) / TargetEdgeLength;
            return Math.Max(d1.VertexStatistics.MaxAbsolute, d2.VertexStatistics.MaxAbsolute) / TargetEdgeLength;
        }

        public QuadRemesher(DMesh3 mesh) { Mesh = mesh; }

        public bool Success { get { return Status == QuadRemeshStatus.Success; } }

        /// <summary>
        /// Checks the result for folded faces and for its distance to the input, by default RefuseFolded: a mesh that closes with the input's topology can still have folded faces or lie far from
        /// the input, eg at thin walls. Report measures both and says in NotCleanReason what is wrong; RefuseFolded turns a folded one, Refuse every one of them, into NotClean, with the mesh in Result. Off gives the
        /// results from before the check. It adds about 0.5 s for an input of 10^4 triangles and 3 to 4 s for one of 10^5 to 10^6 (PolyRemeshCheck: its limits). Self-intersections are counted in <see cref="SelfIntersections"/>
        /// for every checked result, but are not part of NotCleanReason: a Success from the older paths can still cross itself.
        /// </summary>
        public QuadResultCheckMode ResultCheck = QuadResultCheckMode.RefuseFolded;
        /// <summary> the largest two-sided Hausdorff distance to the input of a clean result, in units of TargetEdgeLength (used with ResultCheck only; with RefuseFolded a larger distance starts the second try and is reported, not refused) </summary>
        public double MaxResultDistance = 1.0;
        /// <summary>
        /// On by default, used unless ResultCheck is Off (not with a given Field or Frames): a closed input whose result is not clean is run again at 0.85 and then 0.75 times the target edge (and SizeFunction); the first clean
        /// result (against TargetEdgeLength as asked) is taken, with <see cref="FinerScale"/> its factor and about 1.4 or 1.8 times the faces. A pure-quad first result (PureQuads) is replaced by a pure-quad one only, and one with degenerate faces only by a nearer one (except with Refuse). If neither is clean, with RefuseFolded a folded first result is replaced by the nearer one of the runs without folds.
        /// When the result is still not clean and <see cref="RemeshedCopyKeepsWalls"/> is true (and not a pure-quad Success), a wall-keeping remeshed copy (feature-preserving at 45 degrees when creases exist) is tried at TargetEdgeLength with AlignCreases and CurvatureAlignment = 1.0, including guarded extraction and coarsening/transport variants unless PureQuads is true; a candidate of those fallbacks is taken only if it is clean, has <see cref="SelfIntersections"/> == 0, and keeps at least 0.75 of the input's volume (a candidate that crosses or has less than 0.75 of the input's volume is refused and the next variant is tried), and an earlier Success gives way to a copy fallback only if the new result is nearer (except with Refuse). If every variant fails, crosses, loses too much volume, or is not nearer, the earlier result stays bit for bit.
        /// When a closed input's result is a clean Success (including one rescued by the fallback above) with <see cref="VolumeRatio"/> below 0.90 (and <see cref="RemeshedCopyKeepsWalls"/> and <see cref="ClosedOutputGuard"/> are true, and <see cref="PureQuads"/> is false), all of those wall-keeping copy variants are run on one shared copy and the candidate whose volume is closest to 1.0 (tie-break: smaller <see cref="ResultDistance"/>, then variant order) replaces it if clean, manifold with identical per-component topology, <see cref="SelfIntersections"/> == 0, volume in [0.75, 1.10] and at least 0.02 closer to 1.0, <see cref="ResultDistance"/> at most <see cref="MaxResultDistance"/>, and face count in [0.5, 2.0] times the target count (computed from <see cref="SizeFunction"/> when set); otherwise the earlier result stays bit for bit. Results of the older paths are never refused as NotClean for crossings or volume loss, only counted in <see cref="SelfIntersections"/> and <see cref="VolumeRatio"/>. A clean first result with <see cref="VolumeRatio"/> &gt;= 0.90 (or NaN) starts no run. On Thingi10K models (edge 0.04 of the diagonal) the finer runs alone make 53 of 111 unclean results clean (417 models the two scales were not chosen on; #2535, run 50971268092). Costs up to two finer runs (plus plain-copy comparisons) and the wall-keeping copy fallback.
        /// </summary>
        public bool RetryNotClean = true;
        /// <summary> of the last Compute() with ResultCheck: the number of folded faces of Result (PolyRemeshCheck.FoldedFaces); -1 if not checked (Off, or no result to check, or the check could not run: NotCleanReason) </summary>
        public int FoldedFaces { get; private set; } = -1;
        /// <summary>
        /// of the last Compute() with ResultCheck: pairs of crossing triangles of Result (MeshRepairMetrics.SelfIntersections on Result.ToDMesh3);
        /// -1 if not checked (ResultCheck is Off, no result to check, or the check could not run).
        /// Not part of NotCleanReason: a Success from the older paths can still cross itself; read this property to check for crossings.
        /// </summary>
        public int SelfIntersections { get; private set; } = -1;
        /// <summary>
        /// of the last Compute() with ResultCheck: the volume of the final Result (as triangles) divided by that of Mesh, eg 0.8 if a fifth of the volume is lost; NaN if not checked
        /// (ResultCheck is Off, no result to check, the check could not run), or if Mesh or Result is not closed or Mesh has no volume to speak of.
        /// Walls and rods about as thin as TargetEdgeLength can still get slimmer although ResultDistance stays below 1; when a clean closed result (including one rescued by the unclean fallback) falls below 0.90, <see cref="RetryNotClean"/> runs the wall-keeping volume fallback and this property reports the final result. Not part of NotCleanReason: a Success can still have lost volume if no fallback variant is accepted; read this property.
        /// Only the sum over the whole mesh: a thin rib that is lost on a large body hardly changes it, and parts that are inside out beside others that are not count as negative.
        /// </summary>
        public double VolumeRatio { get; private set; } = double.NaN;
        /// <summary> of the last Compute() with ResultCheck: a certified upper bound of the two-sided Hausdorff distance between Result (as triangles) and Mesh, in units of TargetEdgeLength; NaN if not checked </summary>
        public double ResultDistance { get; private set; } = double.NaN;

        /// <summary>
        /// of the last Compute() with ResultCheck: why the result is not clean (folded or degenerate faces, inside out, farther than MaxResultDistance, or the check could
        /// not run); null if it is clean or was not checked
        /// </summary>
        public string NotCleanReason { get; private set; }

        // the result against the caller's mesh, in the unit scale of ComputeScaled where that is used
        QuadRemeshStatus CheckResult()
        {
            if (Cancellation.IsCancellationRequested) { ResetResults(); return Fail(QuadRemeshStatus.Cancelled, "cancelled"); }
            CheckOwnResult();
            if (Status == QuadRemeshStatus.Cancelled || Cancellation.IsCancellationRequested) { ResetResults(); return Fail(QuadRemeshStatus.Cancelled, "cancelled"); }
            if (RemeshedCopyKeepsWalls && ResultCheck != QuadResultCheckMode.Off && wallRunsTaken != null && wallRunsTaken[0] != 0) {
                bool clean = Status == QuadRemeshStatus.Success && NotCleanReason == null, pure = !PureQuads || PureQuadStatus == PureQuadStatus.Success;
                if (!(clean && pure)) {
                    // (RemeshedCopyKeepsWalls: a run on the copy that keeps walls was taken, but the end is not clean, or not of quads only as asked for: the whole run without
                    // the option decides. So with the option the result is clean, or nearer to the input than the one without it, or the one without it; and quads only if that one is)
                    progressReporter?.BeginStage("retry_plain", 0);
                    if (Cancellation.IsCancellationRequested) { ResetResults(); return Fail(QuadRemeshStatus.Cancelled, "cancelled"); }
                    var plain = (QuadRemesher)MemberwiseClone();
                    plain.Progress = null;
                    plain.progressReporter = null;
                    plain.RemeshedCopyKeepsWalls = false;
                    try {
                        plain.ComputeCore();
                        if (plain.Status == QuadRemeshStatus.Cancelled || Cancellation.IsCancellationRequested) { ResetResults(); return Fail(QuadRemeshStatus.Cancelled, "cancelled"); }
                        plain.CheckOwnResult();
                        if (plain.Status == QuadRemeshStatus.Cancelled || Cancellation.IsCancellationRequested) { ResetResults(); return Fail(QuadRemeshStatus.Cancelled, "cancelled"); }
                    } catch (OperationCanceledException) when (Cancellation.IsCancellationRequested) {
                        ResetResults();
                        return Fail(QuadRemeshStatus.Cancelled, "cancelled");
                    } catch {
                        ResetResults();   // (no result after a throw, #1786)
                        throw;
                    }
                    bool plainSuccess = plain.Status == QuadRemeshStatus.Success;
                    bool losesQuads = !pure && plainSuccess && plain.PureQuadStatus == PureQuadStatus.Success;   // (a mesh of quads only is not given up)
                    bool keep = Status == QuadRemeshStatus.Success && !losesQuads && (clean || plainSuccess && !folded && ResultDistance < plain.ResultDistance);
                    if (!keep) {
                        Adopt(plain, Mesh, plain.RefinementSeconds);
                    } else {
                        FieldSeconds += plain.FieldSeconds; PositionSeconds += plain.PositionSeconds; ExtractSeconds += plain.ExtractSeconds; RefinementSeconds += plain.RefinementSeconds;
                    }
                }
            }
            if (!(Status == QuadRemeshStatus.Success && NotCleanReason == null)) {
                try {
                    TryCreaseAlignedCopyClean();
                    if (Status == QuadRemeshStatus.Cancelled || Cancellation.IsCancellationRequested) { ResetResults(); return Fail(QuadRemeshStatus.Cancelled, "cancelled"); }
                } catch (OperationCanceledException) when (Cancellation.IsCancellationRequested) {
                    ResetResults();
                    return Fail(QuadRemeshStatus.Cancelled, "cancelled");
                } catch {
                    ResetResults();   // (no result after a throw, #1786)
                    throw;
                }
            }
            if (Status == QuadRemeshStatus.Success && NotCleanReason == null && VolumeRatio < MinCleanVolumeRatio) {
                try {
                    TryVolumeCopyClean();
                    if (Status == QuadRemeshStatus.Cancelled || Cancellation.IsCancellationRequested) { ResetResults(); return Fail(QuadRemeshStatus.Cancelled, "cancelled"); }
                } catch (OperationCanceledException) when (Cancellation.IsCancellationRequested) {
                    ResetResults();
                    return Fail(QuadRemeshStatus.Cancelled, "cancelled");
                } catch {
                    ResetResults();   // (no result after a throw, #1786)
                    throw;
                }
            }
            return Status;
        }

        int[] wallRunsTaken;    // (RemeshedCopyKeepsWalls: the number of runs on that copy taken in this Compute(), shared with its finer runs)

        QuadRemeshStatus CheckOwnResult()
        {
            if (Cancellation.IsCancellationRequested) { ResetResults(); return Fail(QuadRemeshStatus.Cancelled, "cancelled"); }
            if (ResultCheck == QuadResultCheckMode.Off || Status != QuadRemeshStatus.Success) return Status;
            progressReporter?.BeginStage("check_result", 1);
            if (Cancellation.IsCancellationRequested) { ResetResults(); return Fail(QuadRemeshStatus.Cancelled, "cancelled"); }
            MeasureResult();
            progressReporter?.CompleteStage("check_result", 1);
            if (Cancellation.IsCancellationRequested) { ResetResults(); return Fail(QuadRemeshStatus.Cancelled, "cancelled"); }
            if (RetryNotClean && NotCleanReason != null && ClosedOutputGuard && Field == null && Frames == null && Mesh.IsClosed()) TryCleanRun();
            if (Cancellation.IsCancellationRequested) { ResetResults(); return Fail(QuadRemeshStatus.Cancelled, "cancelled"); }
            string refused = ResultCheck == QuadResultCheckMode.Refuse ? NotCleanReason : ResultCheck == QuadResultCheckMode.RefuseFolded && ClosedOutputGuard && folded && Mesh.IsClosed() ? NotCleanReason : null;
            return refused != null ? Fail(QuadRemeshStatus.NotClean, "the result is not clean (" + refused + "); Result is that mesh") : Status;
        }

        bool folded;   // folded faces or inside out: what RefuseFolded refuses; false too if the check could not run
        void MeasureResult()
        {
            DPolyMesh result = Result;
            Status = QuadRemeshStatus.NotComputed; Result = null;   // (left if the check throws)
            var check = new PolyRemeshCheck(Mesh, result, TargetEdgeLength);
            bool ran = check.Compute();
            DMesh3 tris = ran ? result.ToDMesh3(out int[] _) : null;
            int crossings = ran ? MeshRepairMetrics.SelfIntersections(tris) : -1;
            double volumeRatio = ran ? RatioOfVolumes(tris, Mesh) : double.NaN;
            Result = result; Status = QuadRemeshStatus.Success;
            if (ran) { FoldedFaces = check.FoldedFaces; ResultDistance = check.Hausdorff; SelfIntersections = crossings; }
            else SelfIntersections = -1;
            VolumeRatio = volumeRatio;
            NotCleanReason = CleanRefusal(ran ? check : null, MaxResultDistance);
            folded = ran && IsFolded(check);
        }

        // volume of result over that of input, both from the centre of the input's box (so that a mesh far from the origin loses no digits); NaN if one is open or the input has no volume
        internal static double RatioOfVolumes(DMesh3 result, DMesh3 input)
        {
            if (!input.IsClosed() || !result.IsClosed()) return double.NaN;
            AxisAlignedBox3d box = input.GetBounds();
            Vector3d o = box.Center;
            Vector2d a = MeshMeasurements.VolumeArea(input, input.TriangleIndices(), v => input.GetVertex(v) - o);
            Vector2d b = MeshMeasurements.VolumeArea(result, result.TriangleIndices(), v => result.GetVertex(v) - o);
            if (!(Math.Abs(a.x) > 1e-9 * a.y * box.DiagonalLength)) return double.NaN;
            double ratio = b.x / a.x;
            return double.IsInfinity(ratio) ? double.NaN : ratio;
        }

        static readonly double[] CleanRunScales = { 0.85, 0.75 };

        // a run of RetryNotClean that has not started
        QuadRemesher FinerRun(double scale)
        {
            Func<Vector3d, double> size = SizeFunction;
            var second = (QuadRemesher)MemberwiseClone();
            second.Progress = null;
            second.progressReporter = null;
            second.TargetEdgeLength = TargetEdgeLength * scale;
            if (size != null) second.SizeFunction = p => scale * size(p);
            second.RetryFinerScales = second.RetryAdaptedEdge = second.RetryAlignCreases = false;   // (their edges are other ones)
            second.sharedScale = scale;
            return second;
        }

        // the finer runs of RetryNotClean, judged against the edge that was asked for; nothing changes unless one is clean
        void TryCleanRun()
        {
            if (Cancellation.IsCancellationRequested) return;
            progressReporter?.BeginStage("retry_clean", 0);
            if (Cancellation.IsCancellationRequested) return;
            Func<Vector3d, double> size = SizeFunction;
            QuadRemesher unfolded = null; double unfoldedScale = 0;
            StartAhead();
            foreach (double scale in CleanRunScales) {
                if (Cancellation.IsCancellationRequested) return;
                QuadRemesher second = FinerRun(scale);
                try {
                    second.ComputeCore();
                    if (second.Status == QuadRemeshStatus.Cancelled || Cancellation.IsCancellationRequested) return;
                    if (second.Status == QuadRemeshStatus.Success) {
                        second.TargetEdgeLength = TargetEdgeLength;
                        second.MeasureResult();
                    }
                } catch (OperationCanceledException) when (Cancellation.IsCancellationRequested) {
                    return;
                } catch {
                    ResetResults();   // (no result after a throw, #1786)
                    throw;
                }
                if (second.Status != QuadRemeshStatus.Success) continue;
                if (PureQuadStatus == PureQuadStatus.Success && second.PureQuadStatus != PureQuadStatus.Success) continue;   // (a mesh of quads only is not given up)
                if (ResultCheck != QuadResultCheckMode.Refuse && !folded && second.ResultDistance >= ResultDistance) continue;   // (a first result that would stay a Success, eg with a degenerate face only, is not given up for a farther one)
                if (second.NotCleanReason == null) {
                    Take(second, scale);
                    return;
                }
                bool freeOfFolds = !second.folded && !double.IsNaN(second.ResultDistance);
                if (freeOfFolds && (unfolded == null || second.ResultDistance < unfolded.ResultDistance)) { unfolded = second; unfoldedScale = scale; }
            }
            if (ResultCheck == QuadResultCheckMode.RefuseFolded && folded && unfolded != null) Take(unfolded, unfoldedScale);

            void Take(QuadRemesher second, double scale)
            {
                Adopt(second, Mesh, 0);
                SizeFunction = size;
                FinerScale = scale;
            }
        }

        internal static bool IsFolded(PolyRemeshCheck check) { return check.FoldedFaces > 0 || check.InsideOut; }

        /// <summary> why a checked result is not clean, null if it is; check null: it could not run </summary>
        internal static string CleanRefusal(PolyRemeshCheck check, double maxDistance)
        {
            if (check == null) return "the check could not run";
            var c = System.Globalization.CultureInfo.InvariantCulture;
            var why = new List<string>();
            if (check.FoldedFaces > 0) why.Add(check.FoldedFaces.ToString(c) + " folded faces");
            if (check.DegenerateFaces.Count > 0) why.Add(check.DegenerateFaces.Count.ToString(c) + " degenerate faces");
            if (check.InsideOut) why.Add("inside out");
            if (!(check.Hausdorff <= maxDistance)) why.Add("distance to the input " + check.Hausdorff.ToString("0.###", c) + " target edges, above MaxResultDistance " + maxDistance.ToString(c));
            return why.Count == 0 ? null : string.Join(", ", why);
        }

        /// <summary>
        /// Runs the remesher. The mesh is processed in a unit scale: a copy with the coordinates times 2^-k, k the binary
        /// exponent of the longest edge, so that a mesh scaled by 2^j gives the same quads bit for bit at every scale and the fourth
        /// powers of the parameterization stay in the double range; Result, SizeFunction and TargetEdgeLength are in the units of the mesh.
        /// Not for a mesh with edge lengths more than 2^200 apart (InvalidInput), nor with a given Field or Frames (they belong to Mesh):
        /// those run in the units of the mesh as before. Positions and the pure-quad repair refer to the scaled copy.
        ///
        /// A closed input (every edge has two triangles) whose run gives NoFaces or a result with a boundary is run once more on a copy of the
        /// mesh refined to edges of at most TargetEdgeLength / 2 (midpoint splits, the longest edge first; an edge whose triangles are all
        /// degenerate is not split; not with a given Field or Frames, and not if the copy would exceed 4 times the input's triangles plus 250000:
        /// a target far below the mesh size stays the NoFaces of the first run). The second run is used if it is a success with a closed result
        /// (or the first run had none); then Positions and the pure-quad repair refer to that copy, and the stage times are those of both runs.
        /// If the result of a closed input still has a boundary, Status is NoFaces with the open mesh in Result. "Closed" means every edge of the
        /// input has two triangles (a mesh with one open component is not closed) and the result has no boundary edge, and neither has its
        /// triangulation (DPolyMesh.ToDMesh3), which also skips no face (#2338: a closed polygon mesh with a face folded over an edge of the mesh
        /// does not triangulate closed; its manifoldness is not judged otherwise).
        /// A closed input that is still refused after that run and after the hole fallback (QuadHoleFill) is run a last time on an isotropically
        /// remeshed copy (Remesher, edges of half the target, projected onto the input; the input's triangulation, long thin triangles of a
        /// CAD tessellation or a decimated mesh, is the usual cause of the refusal): the run is used if it closes as polygons and as triangles, has
        /// the input's Euler characteristic and connected-component count, and covers at least MinOpenCoverage of the input's area; otherwise nothing changes.
        /// With the opt-in RetryFinerScales, RetryAdaptedEdge and RetryAlignCreases the input is run again after that when still refused (see there).
        /// Finally, at the closed-input backstop, a closed result that covers less than MinOpenCoverage of the input's area or does not match
        /// the input's Euler characteristic or connected-component count (owner-decision output change from silent wrong-genus or split/dropped-component
        /// Success to refusal, not retried) is refused as NoFaces with that mesh in Result. A result that closed with the input's topology and coverage before is not
        /// touched by these steps, bit for bit. It is then checked (ResultCheck, RetryNotClean): a clean result with VolumeRatio &gt;= 0.90 (or NaN) stays bit for bit; an unclean one can be replaced by a finer run, by the wall-keeping crease/curvature copy fallbacks (when RemeshedCopyKeepsWalls is true; candidates that cross themselves or drop below 0.75 volume are refused and if all fail, the earlier result stays bit for bit), or refused as NotClean; if the result after those steps is a clean closed Success with VolumeRatio below 0.90 (when RemeshedCopyKeepsWalls, RetryNotClean and ClosedOutputGuard are true and PureQuads is false), the wall-keeping copy variants run to pick a volume-closest clean crossing-free replacement within [0.75, 1.10] volume, MaxResultDistance and [0.5, 2.0] times the target face count (or it stays bit for bit if none qualifies). A Success from the older paths can still cross itself or lose volume if no fallback variant qualifies; read <see cref="SelfIntersections"/> and <see cref="VolumeRatio"/>. Positions and the pure-quad repair then refer to the remeshed copy when that tier was taken.
        /// An open input is guarded by the area its faces cover (Coverage: per connected component of the input, the area of the faces
        /// nearest to it over its area, the least over the components; a ratio, so the same at every scale): a run that gives NoFaces or a
        /// coverage below OpenRetryCoverage (0.9) is run once more on the refined copy, under the same conditions (RefinedCopy makes no copy
        /// without an edge above half the target or above its size budget: then there is no second run), and the second run is used if it is a
        /// success that covers more (or the first run had no result). If the total coverage of an open input (area-weighted over its components)
        /// is below MinOpenCoverage (0.5), Status is NoFaces with those faces in Result. The caller's Mesh is never modified.
        /// </summary>
        public QuadRemeshStatus Compute()
        {
            if (Cancellation.IsCancellationRequested) {
                ResetResults();
                return Fail(QuadRemeshStatus.Cancelled, "cancelled");
            }
            if (Mesh != null && Mesh.TriangleCount > 0 && Field == null && Frames == null && TargetEdgeLength > 0 && !double.IsInfinity(TargetEdgeLength)) {
                if (IntrinsicTriangulation.HasEdgeDisparity(Mesh)) {
                    ResetResults();
                    return Fail(QuadRemeshStatus.InvalidInput, "edge lengths more than 2^200 apart");
                }
                int k = IntrinsicTriangulation.EdgeExponent(Mesh);
                if (k != 0) return ComputeScaled(k);
            }
            wallRunsTaken = new int[1];
            NewShared();
            progressReporter = StageProgressReporter.Create(Progress);
            try {
                ComputeCore();
                if (Status == QuadRemeshStatus.Cancelled || Cancellation.IsCancellationRequested) {
                    ResetResults();
                    return Fail(QuadRemeshStatus.Cancelled, "cancelled");
                }
                CheckResult();
                SetThinWallHint(0);
                return Status;
            } catch (OperationCanceledException) when (Cancellation.IsCancellationRequested) {
                ResetResults();
                return Fail(QuadRemeshStatus.Cancelled, "cancelled");
            } finally {
                progressReporter = null;
                StopAhead();
            }
        }

        QuadRemeshStatus ComputeScaled(int k)
        {
            DMesh3 caller = Mesh;
            double target = TargetEdgeLength;
            Func<Vector3d, double> size = SizeFunction;
            var scaled = new DMesh3(caller);
            foreach (int vid in caller.VertexIndices()) {
                Vector3d p = caller.GetVertex(vid);
                scaled.SetVertex(vid, new Vector3d(ExactPoint3.ScaleB(p.x, -k), ExactPoint3.ScaleB(p.y, -k), ExactPoint3.ScaleB(p.z, -k)));
            }
            double targetU = ExactPoint3.ScaleB(target, -k);
            if (!(targetU > 0)) {
                ResetResults();
                return Fail(QuadRemeshStatus.InvalidInput, "TargetEdgeLength is below the range of the mesh");
            }
            Mesh = scaled; TargetEdgeLength = targetU;
            if (size != null)
                SizeFunction = p => ExactPoint3.ScaleB(size(new Vector3d(ExactPoint3.ScaleB(p.x, k), ExactPoint3.ScaleB(p.y, k), ExactPoint3.ScaleB(p.z, k))), -k);
            progressReporter = StageProgressReporter.Create(Progress);
            try {
                wallRunsTaken = new int[1];
                NewShared();
                ComputeCore();
                if (Status == QuadRemeshStatus.Cancelled || Cancellation.IsCancellationRequested) {
                    ResetResults();
                    return Fail(QuadRemeshStatus.Cancelled, "cancelled");
                }
                CheckResult();
                SetThinWallHint(k);
            } catch (OperationCanceledException) when (Cancellation.IsCancellationRequested) {
                ResetResults();
                return Fail(QuadRemeshStatus.Cancelled, "cancelled");
            } finally {
                progressReporter = null;
                StopAhead();
                Mesh = caller; TargetEdgeLength = target; SizeFunction = size;
            }
            if (AdaptedEdgeLength > 0) AdaptedEdgeLength = ExactPoint3.ScaleB(AdaptedEdgeLength, k);
            if (SuggestedEdgeLength > 0) SuggestedEdgeLength = ExactPoint3.ScaleB(SuggestedEdgeLength, k);
            if (Result != null)
                for (int v = 0; v < Result.VertexCount; ++v) {
                    Vector3d p = Result.GetVertex(v);
                    Result.SetVertex(v, new Vector3d(ExactPoint3.ScaleB(p.x, k), ExactPoint3.ScaleB(p.y, k), ExactPoint3.ScaleB(p.z, k)));
                }
            return Status;
        }

        // What the runs of one Compute() have in common (#3308): the runs of RetryNotClean and the run without RemeshedCopyKeepsWalls (CheckResult) start with the same steps on the same mesh, and some make the
        // same remeshed copy. All steps are deterministic, so a run that takes one from here is the same bit for bit as one that computes it, also if another thread has made it ahead (StartAhead).
        // Only the thread of Compute() changes the tables. The keys are the factors of the edge
        sealed class SharedRuns
        {
            public DMesh3 Mesh;         // (the copies are other meshes, for which nothing is shared)
            public CrossField Field;    // (it does not depend on the edge length)
            public readonly Dictionary<double, Task<QuadRemesher>> Starts = new Dictionary<double, Task<QuadRemesher>>();              // the state before the remeshed copies
            public readonly Dictionary<double, Task<QuadRemesher>>[] CopyRuns = { new Dictionary<double, Task<QuadRemesher>>(), new Dictionary<double, Task<QuadRemesher>>() };  // CopyRun: on the plain copy, on the one that keeps walls
            public CancellationTokenSource Stop;            // of the runs made ahead; null if there are none
            public readonly List<Task> Ahead = new List<Task>();
            public int Taken;           // how often a run took a step from here
        }
        SharedRuns shared;          // (null outside of Compute())
        double sharedScale;         // the factor of the edge of this run in shared; NaN: a run with other settings, which shares nothing
        bool startOnly;             // ComputeCore ends before the remeshed copies
        string startOpen;           // why the result is open there; null if it is closed or there is none
        double copySeconds;         // (CopyRun: the time of the remeshed copy)
        CancellationToken ahead;    // of a run made ahead

        /// <summary> (tests) false: every run of Compute() makes all its steps itself, one after the other </summary>
        internal bool ShareRuns = true;
        /// <summary> (tests) of the last Compute(): how often a run took the steps of another one, and how many were started on other threads and have ended </summary>
        internal int SharedSteps, StepsAhead;

        void NewShared()
        {
            sharedScale = 1;
            SharedSteps = StepsAhead = 0;
            shared = ShareRuns && Field == null && Frames == null && ResultCheck != QuadResultCheckMode.Off && ClosedOutputGuard ? new SharedRuns { Mesh = Mesh } : null;
        }

        bool Shares => shared != null && !double.IsNaN(sharedScale) && ReferenceEquals(Mesh, shared.Mesh);

        // (the probes of the tests see every run, in order)
        bool SharesCopyRuns => Shares && RemeshedCopyProbe == null && RemeshedRunProbe == null;

        // Starts the runs that a first result that is not clean will need on other threads: the finer ones, and the one on the plain copy that CheckResult compares with. StopAhead ends those that were not needed
        void StartAhead()
        {
            if (!Parallel || !SharesCopyRuns || sharedScale != 1 || shared.Stop != null || SizeFunction != null /* (the caller's function may not be made for several threads) */ || Environment.ProcessorCount < 2) return;
            shared.Stop = Cancellation.CanBeCanceled
                ? CancellationTokenSource.CreateLinkedTokenSource(Cancellation)
                : new CancellationTokenSource();
            CancellationToken stop = shared.Stop.Token;
            DMesh3 mesh = Mesh;
            foreach (double scale in CleanRunScales) {
                QuadRemesher run = FinerRun(scale);
                run.Progress = null;
                run.progressReporter = null;
                run.ahead = stop;
                run.startOnly = true;
                Task<QuadRemesher> start = Task.Run(() => { run.ComputeCore(); run.startOnly = false; return run; }, stop);
                shared.Ahead.Add(shared.Starts[scale] = start);
                for (int walls = RemeshedCopyKeepsWalls ? 1 : 0; walls >= 0; --walls) {
                    bool keepWalls = walls == 1;
                    shared.Ahead.Add(shared.CopyRuns[walls][scale] = start.ContinueWith(t => {
                        QuadRemesher r = t.GetAwaiter().GetResult();
                        return r.NeedsCopyRun(r.startOpen) ? r.CopyRun(mesh, keepWalls) : null;
                    }, stop, TaskContinuationOptions.None, TaskScheduler.Default));
                }
            }
            if (RemeshedCopyKeepsWalls && wallRunsTaken[0] > 0 && !shared.CopyRuns[0].ContainsKey(1)) {
                var run = (QuadRemesher)MemberwiseClone();
                run.Progress = null;
                run.progressReporter = null;
                run.ahead = stop;
                shared.Ahead.Add(shared.CopyRuns[0][1] = Task.Run(() => run.CopyRun(mesh, false), stop));
            }
        }

        // the end of Compute(): no run made ahead is left (an exception of one that was not needed is dropped: a serial Compute() would not have made it)
        void StopAhead()
        {
            SharedRuns s = shared;
            shared = null;
            if (s == null) return;
            SharedSteps = s.Taken;
            if (s.Stop == null) return;
            s.Stop.Cancel();
            try { Task.WaitAll(s.Ahead.ToArray()); } catch (AggregateException) { }
            StepsAhead = s.Ahead.Count(t => t.IsCompleted);
            s.Stop.Dispose();
        }

        // all fields of a run on the same mesh with the same settings (except RemeshedCopyKeepsWalls)
        void TakeState(QuadRemesher from)
        {
            bool walls = RemeshedCopyKeepsWalls; Func<Vector3d, double> size = SizeFunction; CancellationToken own = ahead;
            IProgress<OperationProgress> ownProgress = Progress; CancellationToken ownCancel = Cancellation; StageProgressReporter ownReporter = progressReporter;
            foreach (System.Reflection.FieldInfo fi in typeof(QuadRemesher).GetFields(System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.NonPublic))
                fi.SetValue(this, fi.GetValue(from));
            RemeshedCopyKeepsWalls = walls; SizeFunction = size; ahead = own;
            Progress = ownProgress; Cancellation = ownCancel; progressReporter = ownReporter;
        }

        // (a shared run is counted once in the stage times)
        void ClearSeconds() { FieldSeconds = PositionSeconds = ExtractSeconds = RefinementSeconds = copySeconds = 0; }

        // the state of a run that has not started (every result field of the last Compute)
        void ResetResults()
        {
            Status = QuadRemeshStatus.NotComputed; Error = null; FieldStatus = CrossFieldStatus.NotComputed; Result = null; Positions = null;
            FieldSeconds = PositionSeconds = ExtractSeconds = 0;
            CollapsedEdges = RemovedValence2 = DroppedFaces = 0;
            SizeAdaptationApplied = false; CurlBefore = CurlAfter = SizeSeconds = 0; MinSpacing = MaxSpacing = 1;
            RefinementSplits = 0; RefinementSeconds = 0; FallbackFaces = 0; RemeshedRun = false; FinerScale = 1; AdaptedEdgeLength = 0; failedAdaptedEdge = 0; SuggestedEdgeLength = 0; cachedWallMesh = null; cachedWallP05 = -1; AlignCreasesRung = 0;
            FoldedFaces = -1; SelfIntersections = -1; VolumeRatio = double.NaN; ResultDistance = double.NaN; NotCleanReason = null; folded = false;
            PureQuadStatus = PureQuadFirstStatus = PureQuadStatus.NotRequested; PureQuadRetried = false; PureQuadAreaRatio = PureQuadAreaRatioAfterFlow = double.NaN; InvertedTriangles = FlippedQuads = 0; FlowSeconds = RepairSeconds = 0; PureQuadRepair = null;
        }

        QuadRemeshStatus ComputeCore()
        {
            ResetResults();
            if (Cancellation.IsCancellationRequested) return Fail(QuadRemeshStatus.Cancelled, "cancelled");
            if (Mesh == null || Mesh.TriangleCount == 0) return Fail(QuadRemeshStatus.InvalidInput, "no triangles");
            if (!(TargetEdgeLength > 0) || double.IsInfinity(TargetEdgeLength)) return Fail(QuadRemeshStatus.InvalidInput, "TargetEdgeLength must be positive and finite");
            if (!(CornerAngleDegrees >= 0 && CornerAngleDegrees <= 180)) return Fail(QuadRemeshStatus.InvalidInput, "CornerAngleDegrees must be in [0, 180]");
            if (!(CurvatureAlignment >= 0) || double.IsInfinity(CurvatureAlignment)) return Fail(QuadRemeshStatus.InvalidInput, "CurvatureAlignment must be non-negative and finite");
            if (!(CreaseAngleDegrees >= 0 && CreaseAngleDegrees <= 180)) return Fail(QuadRemeshStatus.InvalidInput, "CreaseAngleDegrees must be in [0, 180]");
            // the options that otherwise fail later with another cause or change the result silently (#1786)
            if (MaxFaceSides < 3) return Fail(QuadRemeshStatus.InvalidInput, "MaxFaceSides must be at least 3");
            if (Sweeps < 0) return Fail(QuadRemeshStatus.InvalidInput, "Sweeps must not be negative");
            if (!(MiddleRegularization >= 1e-6)) return Fail(QuadRemeshStatus.InvalidInput, "MiddleRegularization must be at least 1e-6");
            if (!(MismatchLimit >= 0)) return Fail(QuadRemeshStatus.InvalidInput, "MismatchLimit must be non-negative (NaN turned the filter off)");
            if (!(CollapseLength >= 0)) return Fail(QuadRemeshStatus.InvalidInput, "CollapseLength must be non-negative");
            if (ResultCheck != QuadResultCheckMode.Off && !(MaxResultDistance > 0)) return Fail(QuadRemeshStatus.InvalidInput, "MaxResultDistance must be positive (infinity: no limit)");
            if (double.IsNaN(SizeAdaptationMinGain)) return Fail(QuadRemeshStatus.InvalidInput, "SizeAdaptationMinGain is NaN (it never applied the size field)");
            if (PreserveCreases && PureQuads) return Fail(QuadRemeshStatus.InvalidInput, "PreserveCreases and PureQuads cannot be combined (the pure-quad repair does not keep the feature curves)");
            if (SizeAdaptation != SizeAdaptationMode.Off) {
                if (SizeAdaptation != SizeAdaptationMode.Scale && SizeAdaptation != SizeAdaptationMode.ScaleAndRotation) return Fail(QuadRemeshStatus.InvalidInput, "unknown SizeAdaptation");
            }
            // #1797: the extraction needs input edges well below the target edge length (it merges and links the lattice points of the
            // mesh vertices; an input edge that spans about a lattice step or more, eg the long triangles of a cap fan or of a Boolean
            // result, can skip a lattice line and leave a hole). A closed input whose run gives no face or a result with a boundary is run
            // once more on a copy refined to edges of at most half the target (Field and Frames belong to Mesh, so not with them); an input
            // whose first run is closed is not touched (the same result bit for bit as without the refinement)
            DMesh3 caller = Mesh;
            bool closed = caller.IsClosed();
            Task<QuadRemesher> start = null;     // (#3308: another run of this Compute() made the steps up to the remeshed copies)
            bool started = closed && !startOnly && Shares && shared.Starts.TryGetValue(sharedScale, out start);
            if (!started) {
                ComputeStages();
                if (Status == QuadRemeshStatus.Cancelled || Cancellation.IsCancellationRequested)
                    return Fail(QuadRemeshStatus.Cancelled, "cancelled");
            }
            // (#2063: an open input whose faces do not cover it, the same cause, is run once more the same way)
            bool suppliedFieldOrFrames = Field != null || Frames != null;
            bool guarded = ClosedOutputGuard && !suppliedFieldOrFrames;
            // (the first run's coverage: the least over the components, the retry's trigger, and the total, the status's)
            double firstLeast = 0, firstTotal = 0;
            if (guarded && !closed && Status == QuadRemeshStatus.Success) firstLeast = Coverage(Result, caller, out firstTotal);
            bool openShort = !closed && (Status == QuadRemeshStatus.NoFaces || (Status == QuadRemeshStatus.Success && !(firstLeast >= OpenRetryCoverage)));
            double keptTotal = firstTotal;
            // (#2338: the result of a closed input is judged as polygons and as the triangles of DPolyMesh.ToDMesh3, OpenReason; a one-entry
            // memo, so that a result judged by the retry trigger and then by the backstop is triangulated once. At most three triangulations
            // per Compute: the first result, the refined one, and the first again when the refined one is not taken)
            DPolyMesh judged = null; string judgedOpen = null; int judgedEuler = 0;
            Func<DPolyMesh, string> openOf = r => {
                if (r == null) return null;
                if (!ReferenceEquals(r, judged)) { judged = r; judgedOpen = OpenReason(r, out judgedEuler); }
                return judgedOpen;
            };
            if (!started && guarded && (closed ? (Status == QuadRemeshStatus.NoFaces || (Status == QuadRemeshStatus.Success && openOf(Result) != null)) : openShort)) {
                progressReporter?.BeginStage("retry_refine", 0);
                if (Cancellation.IsCancellationRequested) { ResetResults(); return Fail(QuadRemeshStatus.Cancelled, "cancelled"); }
                // (a throw in the refinement or the second run leaves NotComputed and no Result, not the first run's status, #1786)
                QuadRemeshStatus firstStatus = Status; DPolyMesh firstResult = Result;
                Status = QuadRemeshStatus.NotComputed; Result = null;
                bool taken = false;
                var sw = System.Diagnostics.Stopwatch.StartNew();
                int splits;
                DMesh3 fine = RefinedCopy(caller, 0.5 * TargetEdgeLength, out splits);
                double refineSeconds = sw.Elapsed.TotalSeconds;
                if (Cancellation.IsCancellationRequested) { ResetResults(); return Fail(QuadRemeshStatus.Cancelled, "cancelled"); }
                if (fine != null) {
                    // the second run on a copy of this instance (the same settings), so that the first run's results stay if it is not better
                    var second = (QuadRemesher)MemberwiseClone();
                    second.Mesh = fine;
                    second.Progress = null;
                    second.progressReporter = null;
                    second.ResetResults();
                    second.ComputeStages();
                    if (second.Status == QuadRemeshStatus.Cancelled || Cancellation.IsCancellationRequested) { ResetResults(); return Fail(QuadRemeshStatus.Cancelled, "cancelled"); }
                    // taken if it succeeds and is closed (an open input: covers more of it than the first run, by the least over the components and
                    // then by the total, both measured on the caller's mesh as the first run's), or if the first run had no result at all (then the
                    // backstop judges it)
                    bool better;
                    double secondTotal = 0;
                    if (closed) better = openOf(second.Result) == null;
                    else {
                        double secondLeast = second.Status == QuadRemeshStatus.Success ? Coverage(second.Result, caller, out secondTotal) : 0;
                        better = secondLeast > firstLeast || (secondLeast == firstLeast && secondTotal > firstTotal);
                    }
                    if (second.Status == QuadRemeshStatus.Success && (better || firstResult == null)) {
                        double f = FieldSeconds, ps = PositionSeconds, e = ExtractSeconds;
                        IProgress<OperationProgress> ownProgress = Progress; CancellationToken ownCancel = Cancellation; StageProgressReporter ownReporter = progressReporter;
                        foreach (System.Reflection.FieldInfo fi in typeof(QuadRemesher).GetFields(System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.NonPublic))
                            fi.SetValue(this, fi.GetValue(second));
                        Mesh = caller;
                        Progress = ownProgress; Cancellation = ownCancel; progressReporter = ownReporter;
                        RefinementSplits = splits;
                        keptTotal = secondTotal;
                        // the times of both runs (and the refinement) are counted
                        FieldSeconds += f; PositionSeconds += ps; ExtractSeconds += e; RefinementSeconds = refineSeconds;
                        taken = true;
                    }
                }
                if (!taken) { Status = firstStatus; Result = firstResult; }
            }
            // the backstop: a closed input whose result has a boundary (a dropped face or another hole), or whose triangulation is open (#2338),
            // is not a success
            string open = !started && ClosedOutputGuard && Status == QuadRemeshStatus.Success && closed ? openOf(Result) : null;
            // (#2338 option A: only here, where the extraction, its repairs and the refined retry failed, the holes of the result are closed by
            // QuadHoleFill; a result that closed before is never touched)
            if (FallbackApplies(open, HoleFallback, PureQuadStatus)) {
                DPolyMesh filled = QuadHoleFill.TryClose(Result, caller, MaxFaceSides, out int added);
                if (filled != null) { Result = filled; FallbackFaces = added; open = null; }
            }
            if (started) {
                QuadRemesher state = start.GetAwaiter().GetResult();
                if (!RemeshedCopyKeepsWalls) shared.Starts.Remove(sharedScale);     // (the last run that needs it)
                TakeState(state);
                state.ClearSeconds();
                ++shared.Taken;
                open = startOpen;
            } else {
                startOpen = open;
                if (startOnly) return Status;
                if (closed && Shares && RemeshedCopyKeepsWalls) shared.Starts[sharedScale] = Task.FromResult((QuadRemesher)MemberwiseClone());
            }
            if (Cancellation.IsCancellationRequested) { ResetResults(); return Fail(QuadRemeshStatus.Cancelled, "cancelled"); }
            // (the retry on a remeshed copy: only where everything above failed, so a result that closes today is not touched)
            if (guarded && closed && NeedsCopyRun(open) && TryRemeshedRun(caller)) {
                open = null;
                if (Result != null) openOf(Result);
            }
            if (Cancellation.IsCancellationRequested) { ResetResults(); return Fail(QuadRemeshStatus.Cancelled, "cancelled"); }
            // (the opt-in last resort: the same input at a finer target)
            if (RetryFinerScales && guarded && closed && (open != null || Status == QuadRemeshStatus.NoFaces) && TryFinerRun(caller, openOf)) {
                open = null;
                if (Result != null) openOf(Result);
            }
            if (Cancellation.IsCancellationRequested) { ResetResults(); return Fail(QuadRemeshStatus.Cancelled, "cancelled"); }
            // (the opt-in last resort after that: the target edge adapted to the wall thickness)
            if (RetryAdaptedEdge && guarded && closed && (open != null || Status == QuadRemeshStatus.NoFaces) && TryAdaptedRun(caller, openOf)) {
                open = null;
                if (Result != null) openOf(Result);
            }
            if (Cancellation.IsCancellationRequested) { ResetResults(); return Fail(QuadRemeshStatus.Cancelled, "cancelled"); }
            // (the opt-in last resort of all: the same input with the field aligned to its creases)
            if (RetryAlignCreases && !AlignCreases && !PreserveCreases && guarded && closed && (open != null || Status == QuadRemeshStatus.NoFaces) && TryAlignCreasesLadder(caller, openOf)) {
                open = null;
                if (Result != null) openOf(Result);
            }
            if (Cancellation.IsCancellationRequested) { ResetResults(); return Fail(QuadRemeshStatus.Cancelled, "cancelled"); }
            if (open != null)
                Fail(QuadRemeshStatus.NoFaces, "the input is closed but the extracted faces do not close up ("
                    + open + ", DroppedFaces " + DroppedFaces + "); Result is the open mesh");
            if (ClosedOutputGuard && closed && Status == QuadRemeshStatus.NoFaces && suppliedFieldOrFrames)
                Error += ". The input may be too coarse, and a supplied Field or Frames prevents refinement because it belongs to the input mesh. "
                    + "Use a finer mesh, or set Field and Frames to null so the remesher can refine a copy (#1797).";
            // and an open input whose faces cover less than MinOpenCoverage of its total area (#2063; not per component: a small component, eg
            // a scan's debris island or a narrow strip below the lattice size, may stay uncovered while the rest is remeshed)
            // (#2227: and a closed input whose closed result covers less than MinOpenCoverage of its area, eg with whole components or parts of
            // the input missing; #2535: or whose Euler characteristic or connected-component count differs from the input's; a Success of a closed input is closed here, by the backstop)
            if (ClosedOutputGuard && Status == QuadRemeshStatus.Success && closed) {
                Coverage(Result, caller, out double cover, out int callerComps);
                // (the crease ladder also takes a closed input whose result is refused for its coverage: no other tier runs for it)
                if (!CoversEnough(cover) && RetryAlignCreases && !AlignCreases && !PreserveCreases && guarded && TryAlignCreasesLadder(caller, openOf)) {
                    if (Result != null) openOf(Result);
                    Coverage(Result, caller, out cover, out callerComps);
                }
                if (Cancellation.IsCancellationRequested) { ResetResults(); return Fail(QuadRemeshStatus.Cancelled, "cancelled"); }
                if (!CoversEnough(cover))
                    return Fail(QuadRemeshStatus.NoFaces, "the input is closed and the extracted faces cover " + cover.ToString("F3", System.Globalization.CultureInfo.InvariantCulture)
                        + " of its area, below MinOpenCoverage " + MinOpenCoverage.ToString(System.Globalization.CultureInfo.InvariantCulture) + " (" + Result.FaceCount + " faces); Result is those faces");
                string topo = ReferenceEquals(Result, judged)
                    ? TopologyRefusal(Result, caller, judgedEuler, callerComps)
                    : TopologyRefusal(Result, caller, PolyMeshMetrics.Compute(Result).EulerCharacteristic, callerComps);
                if (topo != null)
                    return Fail(QuadRemeshStatus.NoFaces, "the input is closed but the extracted faces have the wrong topology ("
                        + topo + ", " + Result.FaceCount + " faces); Result is those faces");
            }
            if (ClosedOutputGuard && Status == QuadRemeshStatus.Success && !closed) {
                // (the first run's total where it was measured and kept; with a given Field or Frames it was not)
                double cover = guarded ? keptTotal : 0;
                if (!guarded) Coverage(Result, caller, out cover);
                if (!CoversEnough(cover))
                    return Fail(QuadRemeshStatus.NoFaces, "the input is open and the extracted faces cover " + cover.ToString("F3", System.Globalization.CultureInfo.InvariantCulture)
                        + " of its area, below MinOpenCoverage " + MinOpenCoverage.ToString(System.Globalization.CultureInfo.InvariantCulture) + " (" + Result.FaceCount + " faces); Result is those faces");
            }
            return Status;
        }

        // the same vertex ids and the same triangles (ids and vertex indices): a field is indexed by them, so a copy of the mesh (moved
        // vertices included) can carry it and a mesh with other topology cannot. O(T)
        static bool SameIndexing(DMesh3 a, DMesh3 b)
        {
            if (a.MaxVertexID != b.MaxVertexID || a.VertexCount != b.VertexCount || a.MaxTriangleID != b.MaxTriangleID || a.TriangleCount != b.TriangleCount)
                return false;
            for (int v = 0; v < a.MaxVertexID; ++v)
                if (a.IsVertex(v) != b.IsVertex(v)) return false;
            for (int t = 0; t < a.MaxTriangleID; ++t) {
                if (a.IsTriangle(t) != b.IsTriangle(t)) return false;
                if (a.IsTriangle(t) && a.GetTriangle(t) != b.GetTriangle(t)) return false;
            }
            return true;
        }

        static bool OnlyDegenerateTriangles(DMesh3 m, int e)
        {
            Index2i et = m.GetEdgeT(e);
            for (int k = 0; k < 2; ++k) {
                int t = k == 0 ? et.a : et.b;
                if (t == DMesh3.InvalidID) continue;
                Index3i tv = m.GetTriangle(t);
                if (!new TriangleFrame(m.GetVertex(tv.a), m.GetVertex(tv.b), m.GetVertex(tv.c)).Degenerate) return false;
            }
            return true;
        }

        static double EdgeLengthSquared(DMesh3 m, int e)
        {
            Index2i ev = m.GetEdgeV(e);
            return m.GetVertex(ev.a).DistanceSquared(m.GetVertex(ev.b));
        }

        // the stages of a run on Mesh, after the checks of the settings
        QuadRemeshStatus ComputeStages()
        {
            ahead.ThrowIfCancellationRequested();
            if (Cancellation.IsCancellationRequested) return Fail(QuadRemeshStatus.Cancelled, "cancelled");
            StageProgressReporter rep = progressReporter;
            var sw = System.Diagnostics.Stopwatch.StartNew();
            CrossField cf = Field;
            if (cf == null && Shares) cf = shared.Field;
            if (cf == null) {
                if (rep != null) {
                    rep.BeginStage("cross_field", 1);
                    if (Cancellation.IsCancellationRequested) return Fail(QuadRemeshStatus.Cancelled, "cancelled");
                }
                cf = new CrossField(Mesh) { CurvatureAlignment = CurvatureAlignment, AlignCreases = AlignCreases || PreserveCreases, CreaseAngleDegrees = CreaseAngleDegrees };
                cf.Compute();
                FieldSeconds = sw.Elapsed.TotalSeconds;
                if (Shares) shared.Field = cf;
                if (rep != null) {
                    rep.CompleteStage("cross_field", 1);
                    if (Cancellation.IsCancellationRequested) return Fail(QuadRemeshStatus.Cancelled, "cancelled");
                }
            }
            FieldStatus = cf.Status;
            if (!cf.Success)
                return Fail(QuadRemeshStatus.FieldFailed, cf.Status == CrossFieldStatus.NotComputed ? "the given Field was not computed (call its Compute() first)" : cf.Error);
            // the field is indexed by the vertex ids of its mesh: one of a mesh with other ids or triangles is refused (a copy of Mesh is fine)
            if (cf.Mesh == null || cf.Mesh != Mesh && !SameIndexing(cf.Mesh, Mesh))
                return Fail(QuadRemeshStatus.InvalidInput, "Field is a cross field of another mesh (other vertex ids or triangles)");
            var pf = new PositionField(Mesh, cf) {
                TargetEdgeLength = TargetEdgeLength, Sweeps = Sweeps, Parallel = Parallel, CornerAngleDegrees = CornerAngleDegrees,
                MiddleRegularization = MiddleRegularization, PreserveCreases = PreserveCreases,
                CreaseAngleDegrees = CreaseAngleDegrees, ChunkSize = ChunkSize,
                ProgressReporter = rep, ProgressStage = "position_field", Cancellation = Cancellation, AheadCancellation = ahead
            };
            if (SizeAdaptation != SizeAdaptationMode.Off || SizeFunction != null) {
                if (SizeAdaptation != SizeAdaptationMode.Off && SizeAdaptation != SizeAdaptationMode.Scale && SizeAdaptation != SizeAdaptationMode.ScaleAndRotation) return Fail(QuadRemeshStatus.InvalidInput, "unknown SizeAdaptation");
                if (rep != null) {
                    rep.BeginStage("size_adaptation", 1);
                    if (Cancellation.IsCancellationRequested) return Fail(QuadRemeshStatus.Cancelled, "cancelled");
                }
                IntegrableFrames fr = Frames ?? new IntegrableFrames(Mesh, cf);
                fr.Mesh = Mesh; fr.Field = cf; fr.TargetEdgeLength = TargetEdgeLength;
                fr.UseRotation = SizeAdaptation == SizeAdaptationMode.ScaleAndRotation;
                fr.SizeFunction = SizeFunction;
                if (fr.Compute() == IntegrableFramesStatus.InvalidInput) return Fail(QuadRemeshStatus.InvalidInput, fr.Error);
                SizeSeconds = fr.Seconds;
                CurlBefore = fr.CurlBefore; CurlAfter = fr.CurlAfter;
                bool apply = fr.Success && (fr.SizeTargetApplied || (SizeAdaptation != SizeAdaptationMode.Off && fr.CurlBefore > 0 && fr.CurlAfter <= (1 - SizeAdaptationMinGain) * fr.CurlBefore));
                if (apply) {
                    pf.SpacingFactors = fr.Spacing; pf.RotationAngles = fr.Rotation;
                    SizeAdaptationApplied = true; MinSpacing = fr.MinSpacing; MaxSpacing = fr.MaxSpacing;
                }
                if (rep != null) {
                    rep.CompleteStage("size_adaptation", 1);
                    if (Cancellation.IsCancellationRequested) return Fail(QuadRemeshStatus.Cancelled, "cancelled");
                }
            }
            sw.Restart();
            ahead.ThrowIfCancellationRequested();
            if (Cancellation.IsCancellationRequested) return Fail(QuadRemeshStatus.Cancelled, "cancelled");
            Positions = pf;
            if (pf.Compute() != PositionFieldStatus.Success) return Fail(QuadRemeshStatus.PositionFieldFailed, pf.Error);
            PositionSeconds = sw.Elapsed.TotalSeconds; sw.Restart();
            ahead.ThrowIfCancellationRequested();
            if (Cancellation.IsCancellationRequested) return Fail(QuadRemeshStatus.Cancelled, "cancelled");
            if (rep != null) {
                rep.BeginStage("extract", 1);
                if (Cancellation.IsCancellationRequested) return Fail(QuadRemeshStatus.Cancelled, "cancelled");
            }
            Result = Extract(pf);
            ExtractSeconds = sw.Elapsed.TotalSeconds;
            if (rep != null) {
                rep.CompleteStage("extract", 1);
                if (Cancellation.IsCancellationRequested) { Result = null; return Fail(QuadRemeshStatus.Cancelled, "cancelled"); }
            }
            if (Result.FaceCount == 0) { Result = null; return Fail(QuadRemeshStatus.NoFaces, "no face was extracted"); }
            if (PureQuads) {
                if (rep != null) {
                    rep.BeginStage("pure_quads", 1);
                    if (Cancellation.IsCancellationRequested) { Result = null; return Fail(QuadRemeshStatus.Cancelled, "cancelled"); }
                }
                var repFlow = new QuadFlowRepair(Mesh, cf, pf, TargetEdgeLength) { SignPenalty = SignPenalty };
                PureQuadRepair = repFlow;
                PureQuadStatus = PureQuadFirstStatus = repFlow.Run();
                FlowSeconds = repFlow.FlowSeconds; RepairSeconds = repFlow.RepairSeconds;
                // the second attempt, only after a first one that is not Success and whose flow has fixed variables (a mesh with a boundary
                // or a failed setup has none and would fail the same way): the same repair with the fixed variables of the flow freed
                // (QuadFlowRepair.FreeFrozenEdges). It is used only if it is Success; otherwise everything reported is the first attempt's
                if (PureQuadRetry && PureQuadStatus != PureQuadStatus.Success && repFlow.FrozenEdges > 0) {
                    if (Cancellation.IsCancellationRequested) { Result = null; return Fail(QuadRemeshStatus.Cancelled, "cancelled"); }
                    var second = new QuadFlowRepair(Mesh, cf, pf, TargetEdgeLength) { SignPenalty = SignPenalty, FreeFrozenEdges = true };
                    PureQuadRetried = true;
                    PureQuadStatus secondStatus = second.Run();
                    FlowSeconds += second.FlowSeconds; RepairSeconds += second.RepairSeconds;
                    if (secondStatus == PureQuadStatus.Success) { repFlow = second; PureQuadRepair = second; PureQuadStatus = secondStatus; }
                }
                InvertedTriangles = repFlow.InvertedTriangles; FlippedQuads = repFlow.FlippedQuads;
                PureQuadAreaRatio = repFlow.AreaRatio; PureQuadAreaRatioAfterFlow = repFlow.AreaRatioAfterFlow;
                if (PureQuadStatus == PureQuadStatus.Success) Result = repFlow.Result;
                if (rep != null) {
                    rep.CompleteStage("pure_quads", 1);
                    if (Cancellation.IsCancellationRequested) { Result = null; return Fail(QuadRemeshStatus.Cancelled, "cancelled"); }
                }
            }
            Status = QuadRemeshStatus.Success;
            return Status;
        }

        QuadRemeshStatus Fail(QuadRemeshStatus s, string error) { Status = s; Error = error; return s; }

        // ------------------------------------------------------------------------------------------------ extraction

        /// <summary>
        /// test hook (#2354, the checker of the extraction invariants, tests/.../Harness/QuadExtractionInvariants.cs): null (default) changes nothing.
        /// Called in every extraction: "linked" with the graph as linked from the position field (before the cleanup) and the graph vertex of
        /// every level 0 vertex, and "traced" with the graph the faces are traced from (null for the clusters). The graph is the extraction's
        /// own: a probe must not change it
        /// </summary>
        internal Action<string, PolyGraph, PositionField, int[]> ExtractionProbe;

        // ---- creases (PreserveCreases, issue #1452)

        /// <summary> the fraction of the faces that the crease repair may split at most (each split turns two quads into pentagons) </summary>
        internal const double CreaseSplitBudget = 0.03;

        /// <summary>
        /// BuildFaces after the crease repair of CreaseIndex (snap, links, splits). The repair can merge two faces above maxSides (a removed
        /// chord) or a split can grow one above it; each step is kept only if it drops no more faces than the result before it (the plain graph
        /// first), else the result before it stays. At most CreaseSplitBudget of the faces are split, the farthest edges first, so a result with
        /// 90 % quads keeps 84 % and more (up to 6 % of the faces become pentagons).
        /// </summary>
        /// <summary> (tests) off: the crossing edges of the graph are not repaired </summary>
        internal bool SkipCrossingRepair;
        /// <summary>Test switch: no surface-direction repair of the neighbour order at folds (see <see cref="SurfaceRotationRepair"/>); <see cref="SkipCrossingRepair"/> = true switches it off too.</summary>
        internal bool SkipSurfaceRepair;
        // bounds of the surface-direction repair (issue 1689), worst case measured on the 72 shape sweep in the tests: a path of at most
        // SurfaceMaxTriangles triangles per neighbour, a Dijkstra that expands at most SurfaceMaxExpanded triangles; only loops of up to SurfaceMaxLoop
        // vertices are repaired (the figure-8 loops measured are 7 to 12 long; the outer loop of an open input is long and always dropped) and at most
        // SurfaceMaxVertices vertices on them (an input with many folds: the repair is skipped, the cost stays bounded)
        const int SurfaceMaxTriangles = 24, SurfaceMaxExpanded = 400, SurfaceMaxLoop = 32, SurfaceMaxVertices = 256, SurfaceMaxCrossingVertices = 32;

        /// <summary>
        /// edges shorter than this (in units of the edge length, of the local spacing with SizeAdaptation) are collapsed by the cleanup: their end points are one point. Default 0.6 (owner
        /// 2026-11-19; it was 0.4): collapses short boundary edges (open patch 32 -> 17 irregular vertices before #1179, 9 / 99.2 % quads after #1179),
        /// and closed shapes change by at most 2 irregular vertices (QUAD_REMESHING.md 4.2)
        /// </summary>
        public double CollapseLength = 0.6;
    }
}
