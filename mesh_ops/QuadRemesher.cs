// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using g3.CoreMathPort;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary> Result of QuadRemesher.Compute(). </summary>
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
        /// result does not match the input's Euler characteristic or connected-component count (#2535; Result is then those faces, and Error says so)
        /// </summary>
        NoFaces = 4,
        /// <summary> Compute() has not run (the initial value; also left by a Compute() that threw) </summary>
        NotComputed = 5,
        /// <summary>
        /// the result has folded faces or is inside out (by default, QuadRemesher.ResultCheck = RefuseFolded, for a closed input); with ResultCheck = Refuse also: it has degenerate faces, lies farther
        /// than MaxResultDistance from the input or could not be checked (Result is that mesh, FoldedFaces and ResultDistance are its measures, and Error says what)
        /// </summary>
        NotClean = 6
    }

    /// <summary> QuadRemesher.ResultCheck: whether the result is checked for folded faces and for its distance to the input (PolyRemeshCheck). </summary>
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
    /// cleanup, after the same paper (written from the paper; docs/design/QUAD_REMESHING.md stage 2). Mostly quads with a few
    /// triangles, pentagons and hexagons near the singularities.
    ///
    /// The extraction: two neighbouring vertices whose lattice points are the same are merged (union-find over the edges of the
    /// mesh), neighbours with lattice points one step apart become an edge of the polygon graph, and the faces are traced in the
    /// tangent planes. See Cleanup for the repairs that follow.
    ///
    /// Coarse input (#1797): the extraction needs mesh edges well below TargetEdgeLength. When Field and Frames are both null, a closed input
    /// whose run gives no face or a result with a boundary (eg the long triangles of a cap fan or of a Boolean result) is run once more on a copy
    /// refined by midpoint splits to edges of at most half the target. A supplied Field or Frames belongs to the input mesh and prevents the retry.
    /// If that run reports NoFaces on a closed input, use a finer mesh or leave both Field and Frames null to allow the retry. A closed input
    /// whose result still has a boundary reports NoFaces, and so does one whose closed result covers less than MinOpenCoverage of its area (#2227)
    /// or does not match the input's Euler characteristic or connected-component count (#2535). So Success on a closed input means a closed result
    /// over at least half of it with the input's Euler characteristic and connected-component count.
    /// An open input (#2063) whose run gives no face, or faces that cover less than 0.9 of a component of it, is run once more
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
    public class QuadRemesher
    {
        public DMesh3 Mesh;
        /// <summary>
        /// optional: a computed cross field of Mesh or of a copy of it. One that was not computed successfully is FieldFailed; one whose mesh
        /// has other vertex ids or other triangles (ids and vertex indices), or no mesh, is InvalidInput. The positions are not compared: a
        /// copy with moved vertices carries the field. A supplied field disables the refined-copy retry for coarse inputs (#1797).
        /// </summary>
        public CrossField Field;
        /// <summary> the edge length of the quads </summary>
        public double TargetEdgeLength = 0;
        /// <summary> Gauss-Seidel sweeps per level of the position field </summary>
        public int Sweeps = 20;
        /// <summary> several threads; the result is the same bit for bit. The runs of RetryNotClean are then made side by side (not with a SizeFunction), which takes up to about three times the processor time where the first of them is already clean; false: one after the other </summary>
        public bool Parallel = true;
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
        /// rim (issue #1452). Each step is kept only if it drops no more faces than the result before it. On a shape thinner than 0.25 edge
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
        /// closed smooth shapes (sphere, torus) at the price of edge lengths that vary by a factor of about 2 (docs/design/QUAD_REMESHING.md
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
        /// the spacing, the rotation and the curl. A supplied Frames instance disables the refined-copy retry for coarse inputs (#1797).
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
        /// Opt-in, off by default (#2535): a closed input that is still refused after the refined copy, the hole fallback and the remeshed copy is run again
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
        /// Opt-in, off by default (#2535): a closed input that is still refused after everything above (and RetryFinerScales, if set) is run once more at a target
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
        /// Opt-in, off by default (#2535, track 5): a closed input that is still refused after everything above is run again with AlignCreases on, one rung of
        /// <see cref="AlignCreasesLadder"/> (the crease angle in degrees) after the other, each a whole run with its own tiers; the first rung that closes as RemeshedRefusal judges it
        /// is the result. A result that closes without this tier is unchanged bit for bit; nothing runs if AlignCreases is already on.
        /// Slow: every rung is a whole run with its own tiers (median 43 s per closed model on the benchmark corpus, up to 144 s, ABC up to 199 s), over the 20 s per input
        /// of the library rules, and there is no time budget yet (#2809).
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
        /// loses its result and none becomes a success that is too far away. That needs ResultCheck: with Off nothing is measured and the first run stays. An input that needs no remeshed copy is unchanged bit for bit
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

        /// <summary> the status of the last Compute(); NotComputed before the first (it started as Success, #1786) </summary>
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
        /// Checks the result for folded faces and for its distance to the input (#2535), by default RefuseFolded: a mesh that closes with the input's topology can still have folded faces or lie far from
        /// the input, eg at thin walls. Report measures both and says in NotCleanReason what is wrong; RefuseFolded turns a folded one, Refuse every one of them, into NotClean, with the mesh in Result. Off gives the
        /// results from before the check. It adds about 0.5 s for an input of 10^4 triangles and 3 to 4 s for one of 10^5 to 10^6 (PolyRemeshCheck: its limits; self-intersections without a fold are not counted).
        /// </summary>
        public QuadResultCheckMode ResultCheck = QuadResultCheckMode.RefuseFolded;
        /// <summary> the largest two-sided Hausdorff distance to the input of a clean result, in units of TargetEdgeLength (used with ResultCheck only; with RefuseFolded a larger distance starts the second try and is reported, not refused) </summary>
        public double MaxResultDistance = 1.0;
        /// <summary>
        /// On by default, used unless ResultCheck is Off (#2535; not with a given Field or Frames): a closed input whose result is not clean is run again at 0.85 and then 0.75 times the target edge (and SizeFunction); the first clean
        /// result (against TargetEdgeLength as asked) is taken, with <see cref="FinerScale"/> its factor and about 1.4 or 1.8 times the faces. A pure-quad first result (PureQuads) is replaced by a pure-quad one only, and one with degenerate faces only by a nearer one (except with Refuse). If neither is clean the first result stays, bit for bit; only with RefuseFolded a folded first result is replaced by the nearer one of the runs without folds. A clean
        /// first result starts no run. On Thingi10K models (edge 0.04 of the diagonal) it makes 53 of 111 unclean results clean (417 models the two scales were not chosen on; #2535, run 50971268092). Costs up to two more runs and checks
        /// </summary>
        public bool RetryNotClean = true;
        /// <summary> of the last Compute() with ResultCheck: the number of folded faces of Result (PolyRemeshCheck.FoldedFaces); -1 if not checked (Off, or no result to check, or the check could not run: NotCleanReason) </summary>
        public int FoldedFaces { get; private set; } = -1;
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
            CheckOwnResult();
            if (!RemeshedCopyKeepsWalls || ResultCheck == QuadResultCheckMode.Off || wallRunsTaken == null || wallRunsTaken[0] == 0) return Status;
            bool clean = Status == QuadRemeshStatus.Success && NotCleanReason == null, pure = !PureQuads || PureQuadStatus == PureQuadStatus.Success;
            if (clean && pure) return Status;
            // (RemeshedCopyKeepsWalls: a run on the copy that keeps walls was taken, but the end is not clean, or not of quads only as asked for: the whole run without
            // the option decides. So with the option the result is clean, or nearer to the input than the one without it, or the one without it; and quads only if that one is)
            var plain = (QuadRemesher)MemberwiseClone();
            plain.RemeshedCopyKeepsWalls = false;
            try {
                plain.ComputeCore();
                plain.CheckOwnResult();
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
            return Status;
        }

        int[] wallRunsTaken;    // (RemeshedCopyKeepsWalls: the number of runs on that copy taken in this Compute(), shared with its finer runs)

        QuadRemeshStatus CheckOwnResult()
        {
            if (ResultCheck == QuadResultCheckMode.Off || Status != QuadRemeshStatus.Success) return Status;
            MeasureResult();
            if (RetryNotClean && NotCleanReason != null && ClosedOutputGuard && Field == null && Frames == null && Mesh.IsClosed()) TryCleanRun();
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
            Result = result; Status = QuadRemeshStatus.Success;
            if (ran) { FoldedFaces = check.FoldedFaces; ResultDistance = check.Hausdorff; }
            NotCleanReason = CleanRefusal(ran ? check : null, MaxResultDistance);
            folded = ran && IsFolded(check);
        }

        static readonly double[] CleanRunScales = { 0.85, 0.75 };

        // a run of RetryNotClean that has not started
        QuadRemesher FinerRun(double scale)
        {
            Func<Vector3d, double> size = SizeFunction;
            var second = (QuadRemesher)MemberwiseClone();
            second.TargetEdgeLength = TargetEdgeLength * scale;
            if (size != null) second.SizeFunction = p => scale * size(p);
            second.RetryFinerScales = second.RetryAdaptedEdge = second.RetryAlignCreases = false;   // (their edges are other ones)
            second.sharedScale = scale;
            return second;
        }

        // the finer runs of RetryNotClean, judged against the edge that was asked for; nothing changes unless one is clean
        void TryCleanRun()
        {
            Func<Vector3d, double> size = SizeFunction;
            QuadRemesher unfolded = null; double unfoldedScale = 0;
            StartAhead();
            foreach (double scale in CleanRunScales) {
                QuadRemesher second = FinerRun(scale);
                try {
                    second.ComputeCore();
                    if (second.Status == QuadRemeshStatus.Success) {
                        second.TargetEdgeLength = TargetEdgeLength;
                        second.MeasureResult();
                    }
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
        /// Runs the remesher. The mesh is processed in a unit scale (#1377): a copy with the coordinates times 2^-k, k the binary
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
        /// remeshed copy (#2535; Remesher, edges of half the target, projected onto the input; the input's triangulation, long thin triangles of a
        /// CAD tessellation or a decimated mesh, is the usual cause of the refusal): the run is used if it closes as polygons and as triangles, has
        /// the input's Euler characteristic and connected-component count, and covers at least MinOpenCoverage of the input's area; otherwise nothing changes.
        /// With the opt-in RetryFinerScales, RetryAdaptedEdge and RetryAlignCreases the input is run again after that when still refused (see there).
        /// Finally, at the closed-input backstop, a closed result that covers less than MinOpenCoverage of the input's area (#2227) or does not match
        /// the input's Euler characteristic or connected-component count (#2535; owner-decision output change from silent wrong-genus or split/dropped-component
        /// Success to refusal, not retried) is refused as NoFaces with that mesh in Result. A result that closed with the input's topology and coverage before is not
        /// touched by these steps, bit for bit. It is then checked (ResultCheck, RetryNotClean): a clean result stays, an unclean one can be replaced by a finer run or refused as NotClean. Positions and the pure-quad repair then refer to the remeshed copy when that tier was taken.
        /// An open input (#2063) is guarded by the area its faces cover (Coverage: per connected component of the input, the area of the faces
        /// nearest to it over its area, the least over the components; a ratio, so the same at every scale): a run that gives NoFaces or a
        /// coverage below OpenRetryCoverage (0.9) is run once more on the refined copy, under the same conditions (RefinedCopy makes no copy
        /// without an edge above half the target or above its size budget: then there is no second run), and the second run is used if it is a
        /// success that covers more (or the first run had no result). If the total coverage of an open input (area-weighted over its components)
        /// is below MinOpenCoverage (0.5), Status is NoFaces with those faces in Result. The caller's Mesh is never modified.
        /// </summary>
        public QuadRemeshStatus Compute()
        {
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
            try {
                ComputeCore();
                return CheckResult();
            } finally {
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
            try {
                wallRunsTaken = new int[1];
                NewShared();
                ComputeCore();
                CheckResult();
            } finally {
                StopAhead();
                Mesh = caller; TargetEdgeLength = target; SizeFunction = size;
            }
            if (AdaptedEdgeLength > 0) AdaptedEdgeLength = ExactPoint3.ScaleB(AdaptedEdgeLength, k);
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
            shared.Stop = new CancellationTokenSource();
            CancellationToken stop = shared.Stop.Token;
            DMesh3 mesh = Mesh;
            foreach (double scale in CleanRunScales) {
                QuadRemesher run = FinerRun(scale);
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
            foreach (System.Reflection.FieldInfo fi in typeof(QuadRemesher).GetFields(System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.NonPublic))
                fi.SetValue(this, fi.GetValue(from));
            RemeshedCopyKeepsWalls = walls; SizeFunction = size; ahead = own;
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
            RefinementSplits = 0; RefinementSeconds = 0; FallbackFaces = 0; RemeshedRun = false; FinerScale = 1; AdaptedEdgeLength = 0; AlignCreasesRung = 0;
            FoldedFaces = -1; ResultDistance = double.NaN; NotCleanReason = null; folded = false;
            PureQuadStatus = PureQuadFirstStatus = PureQuadStatus.NotRequested; PureQuadRetried = false; PureQuadAreaRatio = PureQuadAreaRatioAfterFlow = double.NaN; InvertedTriangles = FlippedQuads = 0; FlowSeconds = RepairSeconds = 0; PureQuadRepair = null;
        }

        QuadRemeshStatus ComputeCore()
        {
            ResetResults();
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
            if (!started) ComputeStages();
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
                // (a throw in the refinement or the second run leaves NotComputed and no Result, not the first run's status, #1786)
                QuadRemeshStatus firstStatus = Status; DPolyMesh firstResult = Result;
                Status = QuadRemeshStatus.NotComputed; Result = null;
                bool taken = false;
                var sw = System.Diagnostics.Stopwatch.StartNew();
                int splits;
                DMesh3 fine = RefinedCopy(caller, 0.5 * TargetEdgeLength, out splits);
                double refineSeconds = sw.Elapsed.TotalSeconds;
                if (fine != null) {
                    // the second run on a copy of this instance (the same settings), so that the first run's results stay if it is not better
                    var second = (QuadRemesher)MemberwiseClone();
                    second.Mesh = fine;
                    second.ResetResults();
                    second.ComputeStages();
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
                        foreach (System.Reflection.FieldInfo fi in typeof(QuadRemesher).GetFields(System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.NonPublic))
                            fi.SetValue(this, fi.GetValue(second));
                        Mesh = caller;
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
            // (the retry on a remeshed copy: only where everything above failed, so a result that closes today is not touched)
            if (guarded && closed && NeedsCopyRun(open) && TryRemeshedRun(caller)) {
                open = null;
                if (Result != null) openOf(Result);
            }
            // (the opt-in last resort: the same input at a finer target)
            if (RetryFinerScales && guarded && closed && (open != null || Status == QuadRemeshStatus.NoFaces) && TryFinerRun(caller, openOf)) {
                open = null;
                if (Result != null) openOf(Result);
            }
            // (the opt-in last resort after that: the target edge adapted to the wall thickness)
            if (RetryAdaptedEdge && guarded && closed && (open != null || Status == QuadRemeshStatus.NoFaces) && TryAdaptedRun(caller, openOf)) {
                open = null;
                if (Result != null) openOf(Result);
            }
            // (the opt-in last resort of all: the same input with the field aligned to its creases)
            if (RetryAlignCreases && !AlignCreases && !PreserveCreases && guarded && closed && (open != null || Status == QuadRemeshStatus.NoFaces) && TryAlignCreasesLadder(caller, openOf)) {
                open = null;
                if (Result != null) openOf(Result);
            }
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

        /// <summary>
        /// #2338: why the result of a closed input is open, null if it is closed (and for no result). Open is a boundary of the polygon mesh
        /// ("N boundary vertices"), or a closed polygon mesh whose triangulation (DPolyMesh.ToDMesh3, the triangles a caller gets) skips a face
        /// or leaves an edge with one triangle: eg a hexagon folded over an edge that two other faces share, so that every ear of it is blocked,
        /// its cut repeats that edge and DMesh3 refuses the triangles of one face. Topology only (the triangulation's comparisons are the same
        /// at every power-of-two scale), O(faces)
        /// </summary>
        internal static string OpenReason(DPolyMesh r)
        {
            return OpenReason(r, out int _);
        }

        internal static string OpenReason(DPolyMesh r, out int euler)
        {
            euler = 0;
            if (r == null) return null;
            PolyMeshMetrics pm = PolyMeshMetrics.Compute(r);
            euler = pm.EulerCharacteristic;
            int boundary = pm.BoundaryVertices;
            if (boundary > 0) return boundary + " boundary vertices";
            var skipped = new List<int>();
            DMesh3 tris = r.ToDMesh3(out int[] _, skipped);
            int openEdges = 0;
            foreach (int e in tris.BoundaryEdgeIndices()) ++openEdges;
            if (skipped.Count == 0 && openEdges == 0) return null;
            return "closed as polygons, but their triangulation (DPolyMesh.ToDMesh3) is open: skipped faces " + skipped.Count + ", open edges " + openEdges;
        }

        /// <summary>
        /// The least share of an open input's total area that the faces of a Success cover (#2063): one half (area-weighted over the components,
        /// so a small component below the lattice size may stay uncovered while the rest passes; the retry is triggered per component).
        /// Derivation: the boundary of an open input is a lattice constraint (PositionField), so a run whose mesh edges are well below the target
        /// covers the input except for the cells that the boundary cuts, a strip along it; on height grids (flat and curved, 4 to 32 cells
        /// across) at targets of 0.03 to 0.4 of the side, the run on the refined copy covers 0.99 to 1.0 at every one. A run whose mesh edges
        /// exceed the target skips lattice lines: 0.004 to 0.77 there (the 8 x 8 grid of #2063: 1 face, 0.4 % of it). Coverage is not a
        /// separator of the two: a coarse run can cover 0.5 to 0.77, so such a run is retried (below OpenRetryCoverage) and the better run kept.
        /// The threshold of the status is the bound a result must meet whatever its cause: below half of the surface, the faces are not a
        /// remeshing of the input, and the failures of #2063 (a few faces where a hundred belong) are far below it.
        /// </summary>
        public const double MinOpenCoverage = 0.5;

        /// <summary> the status test of an open input's total coverage: at least MinOpenCoverage; false for NaN </summary>
        internal static bool CoversEnough(double totalCoverage) { return totalCoverage >= MinOpenCoverage; }

        /// <summary>
        /// An open input whose first run covers less than this share (of a component, see Compute) is run once more on the refined copy (#2063):
        /// 0.9, below the 0.97 to 1.0 of the runs whose mesh edges are well below the target (where RefinedCopy makes no copy anyway: no edge
        /// above half the target) and above the 0.5 to 0.77 of the coarse runs that the refined copy covers (0.99 to 1.0)
        /// </summary>
        internal const double OpenRetryCoverage = 0.9;

        /// <summary>
        /// The share of the mesh's area that the faces cover, the least over the mesh's connected components: per component, the area of the
        /// faces (each fanned from its first vertex) whose centroid is nearest to a triangle of that component, over the component's area (so a
        /// component without faces is not hidden by a large one that has them; a component of zero area is not counted). total: the area of
        /// those faces over the area of the mesh (area-weighted). 0 without a result or area. Ratios of sums of products: the same bits at every
        /// power-of-two scale
        /// </summary>
        internal static double Coverage(DPolyMesh r, DMesh3 mesh, out double total)
        {
            return Coverage(r, mesh, out total, out int _);
        }

        internal static double Coverage(DPolyMesh r, DMesh3 mesh, out double total, out int inputComponents)
        {
            total = 0;
            inputComponents = 0;
            if (r == null) return 0;
            var mcc = new MeshConnectedComponents(mesh);
            mcc.FindConnectedT();
            int nc = mcc.Count;
            inputComponents = nc;
            if (nc == 0) return 0;
            var compOf = new int[mesh.MaxTriangleID];
            var meshArea = new double[nc];
            for (int c = 0; c < nc; ++c)
                foreach (int t in mcc[c].Indices) { compOf[t] = c; meshArea[c] += mesh.GetTriArea(t); }
            DMeshAABBTree3 tree = nc > 1 ? new DMeshAABBTree3(mesh, true) : null;
            var faceArea = new double[nc];
            for (int f = 0; f < r.FaceCount; ++f) {
                int n = r.FaceVertexCount(f);
                Vector3d p0 = r.GetVertex(r.GetFaceVertex(f, 0)), centroid = p0;
                double a = 0;
                for (int k = 1; k < n; ++k) {
                    Vector3d pk = r.GetVertex(r.GetFaceVertex(f, k));
                    centroid += pk;
                    if (k + 1 < n) a += 0.5 * (pk - p0).Cross(r.GetVertex(r.GetFaceVertex(f, k + 1)) - p0).Length;
                }
                int comp = 0;
                if (tree != null) {
                    int t = tree.FindNearestTriangle(centroid / n);
                    if (t == DMesh3.InvalidID) continue;
                    comp = compOf[t];
                }
                faceArea[comp] += a;
            }
            double least = double.MaxValue, faces = 0, all = 0;
            for (int c = 0; c < nc; ++c) {
                faces += faceArea[c]; all += meshArea[c];
                if (meshArea[c] > 0) least = Math.Min(least, faceArea[c] / meshArea[c]);
            }
            total = all > 0 ? faces / all : 0;
            return least == double.MaxValue ? 0 : least;
        }

        // the rounds of RefinedCopy without the longest edge's squared length halving after which the copy is given up (copies that finish have at most 7 in about 10,000 random ones, 4 in 900 of the tests, 0 on 10 Thingi10K models)
        internal const int MaxStalledRounds = 32;

        /// <summary>
        /// A copy of the mesh whose edges are at most maxEdge long, by midpoint splits (the longest edge first, ties by edge id), or null if
        /// no edge is longer than maxEdge or the copy would exceed its size budget (4 times the input's triangles plus 250000; checked before
        /// the splits with an estimate of 8 triangles per maxEdge^2 of area, and during them, where the limit is 4 times the larger of that estimate and the input's triangles plus 4 per maxEdge of edge length, plus 1000: #2227). Midpoints are exact under power of two scalings, and the order of the splits depends on the lengths and ids only,
        /// so the copy is deterministic and the same at every 2^k scale up to the scaling. Vertex ids of the input are kept. Edges whose triangles are all degenerate stay. Null too if
        /// the splits only give new edges as long (MaxStalledRounds, #3342): such a copy would grow over its size budget.
        /// </summary>
        internal static DMesh3 RefinedCopy(DMesh3 mesh, double maxEdge, out int splits)
        {
            return RefinedCopy(mesh, maxEdge, out splits, out int _);
        }

        /// <summary>As above; workTriangles is the largest triangle count the working copy reached, also in a run that gives up (the deterministic measure of the work done: a test bounds it, not the time).</summary>
        internal static DMesh3 RefinedCopy(DMesh3 mesh, double maxEdge, out int splits, out int workTriangles)
        {
            splits = 0;
            workTriangles = 0;
            double max2 = maxEdge * maxEdge;
            if (!(max2 > 0) || double.IsInfinity(max2)) return null;
            bool any = false;
            foreach (int e in mesh.EdgeIndices())
                if (EdgeLengthSquared(mesh, e) > max2) { any = true; break; }
            if (!any) return null;
            // the size budget: the copy has some 4 to 8 triangles per maxEdge^2 of area (measured on boxes and Boolean results), and the second run
            // costs about 25 microseconds per triangle; above 4 times the input plus 250000 triangles (some 5 s more) the copy is not made, so a
            // target far below the mesh size stays the fast NoFaces of the first run (#1812 review)
            double area = 0;
            foreach (int t in mesh.TriangleIndices()) area += mesh.GetTriArea(t);
            double budget = 4.0 * mesh.TriangleCount + 250000;
            double estimate = mesh.TriangleCount + 8 * (area / max2);
            if (!(estimate <= budget)) return null;
            // (#2227: the copy of a mesh with needle triangles, whose edges stay as they are, can keep regenerating long edges: 130000
            // triangles and 40 s for an input of 52 triangles where the estimate says 4500. The copies of 113 closed inputs had up to 2.45 times
            // the estimate; at 4 times and 1000 triangles the copy is given up, as one over the budget. The estimate of needle triangles
            // (a strip of 1 x 1e-9: area 0) is the other one, 4 triangles per bound along their edges)
            double edgeSum = 0;
            foreach (int e in mesh.EdgeIndices()) edgeSum += Math.Sqrt(EdgeLengthSquared(mesh, e)) / maxEdge;
            double cap = Math.Min(budget, 4 * Math.Max(estimate, mesh.TriangleCount + 4 * edgeSum) + 1000);
            var m = new DMesh3(mesh);
            var failed = new HashSet<int>();
            var longEdges = new List<KeyValuePair<double, int>>();
            double longest = double.MaxValue; int stalled = 0;
            while (true) {
                longEdges.Clear();
                foreach (int e in m.EdgeIndices()) {
                    double l2 = EdgeLengthSquared(m, e);
                    if (l2 > max2 && !failed.Contains(e)) longEdges.Add(new KeyValuePair<double, int>(l2, e));
                }
                if (longEdges.Count == 0) break;
                longEdges.Sort((x, y) => x.Key != y.Key ? y.Key.CompareTo(x.Key) : x.Value.CompareTo(y.Value));
                // (#3342: next to an edge that stays as it is, the split of an edge gives another one of its length, without end: 4 edges in each of
                // 6500 rounds and 11 s up to the cap, where the copy is given up. A round splits every long edge, so otherwise the longest one halves within a few)
                if (longEdges[0].Key < 0.5 * longest) { longest = longEdges[0].Key; stalled = 0; }
                else if (++stalled >= MaxStalledRounds) { splits = 0; return null; }
                foreach (var kv in longEdges) {
                    int e = kv.Value;
                    if (!m.IsEdge(e) || !(EdgeLengthSquared(m, e) > max2)) continue;
                    // the midpoint of an edge whose triangles are all degenerate (the test of the cross field, TriangleFrame.Degenerate)
                    // would be a vertex with only degenerate triangles, which the cross field refuses (CrossFieldStatus.InvalidMesh): such an
                    // edge stays as it is
                    if (OnlyDegenerateTriangles(m, e)) { failed.Add(e); continue; }
                    DMesh3.EdgeSplitInfo info;
                    if (m.SplitEdge(e, out info) != MeshResult.Ok) { failed.Add(e); continue; }
                    ++splits;
                    workTriangles = m.TriangleCount;
                    if (m.TriangleCount > cap) { splits = 0; return null; }
                }
            }
            return m;
        }

        /// <summary>
        /// The last run of a closed input whose result does not close (#2535: on 850 closed Thingi10K models the default run closes 14 %, the run on an
        /// isotropic copy 57 %): the extraction links lattice points of the input's vertices, which the long thin triangles of a CAD tessellation or a
        /// Boolean result break. Runs the whole of ComputeCore on RemeshedCopy of the input (its own refined copy and hole fallback included, no further remeshed copy) and takes the run if it succeeds, closes as polygons and as triangles
        /// (judged by openOf), has the Euler characteristic of the input (a remesh that collapses a thin handle changes it: 22 of 486 successes on the
        /// corpus) and covers at least MinOpenCoverage of the input's area (measured on the input, not on the copy); then Positions and the pure-quad repair refer to that copy, the stage times are those of all runs, and RemeshedRun is true.
        /// Returns whether the run was taken; if not, nothing of this instance changes.
        /// </summary>
        bool TryRemeshedRun(DMesh3 caller)
        {
            var sw = System.Diagnostics.Stopwatch.StartNew();
            RemeshedCopyAngleProbe?.Invoke(RemeshedCopyFeatureAngle);
            bool shares = SharesCopyRuns, withPlain = RemeshedCopyKeepsWalls;
            // (the copy that keeps thin walls first; if its run is not taken, the plain copy, so that no input loses the result it has without the option)
            for (int walls = RemeshedCopyKeepsWalls ? 1 : 0; walls >= 0; --walls) {
                double secondsBefore = sw.Elapsed.TotalSeconds;     // (a run that was not taken)
                Task<QuadRemesher> made = null;
                bool found = shares && shared.CopyRuns[walls].TryGetValue(sharedScale, out made);
                if (found) ++shared.Taken;
                QuadRemesher second = found ? made.GetAwaiter().GetResult() : CopyRun(caller, walls == 1);
                if (shares && walls == 0 && withPlain) shared.CopyRuns[0][sharedScale] = found ? made : Task.FromResult(second);     // (the run without RemeshedCopyKeepsWalls needs it again)
                else if (found) shared.CopyRuns[walls].Remove(sharedScale);
                if (second == null) continue;
                Adopt(second, caller, secondsBefore + second.copySeconds);
                second.ClearSeconds();
                if (walls == 1 && wallRunsTaken != null) wallRunsTaken[0]++;
                RemeshedRun = true;
                return true;
            }
            return false;
        }

        // whether a closed input is run on a remeshed copy: the steps before gave no closed result
        bool NeedsCopyRun(string open) { return RemeshRetry && (open != null || Status == QuadRemeshStatus.NoFaces); }

        // the run of TryRemeshedRun on one of the two copies; null if it is not taken. Changes nothing of this instance
        QuadRemesher CopyRun(DMesh3 caller, bool keepWalls)
        {
            var sw = System.Diagnostics.Stopwatch.StartNew();
            DMesh3 copy = RemeshedCopy(caller, 0.5 * TargetEdgeLength, RemeshedCopyFeatureAngle, keepWalls, Parallel, ahead);
            double seconds = sw.Elapsed.TotalSeconds;
            if (RemeshedCopyProbe != null) copy = RemeshedCopyProbe(copy, keepWalls);
            if (copy == null) return null;
            var second = (QuadRemesher)MemberwiseClone();
            second.Mesh = copy;
            second.RemeshRetry = false;
            second.RetryAdaptedEdge = false;     // (the adapted edge is judged on the input, not on its remeshed copy)
            second.RetryAlignCreases = false;     // (the crease ladder is the last tier of the top level only)
            second.ComputeCore();       // (the whole run on the copy: its own refined copy and hole fallback, but no third level)
            RemeshedRunProbe?.Invoke(second, keepWalls);
            if (second.Status != QuadRemeshStatus.Success || RemeshedRefusal(second.Result, caller, OpenReason(second.Result)) != null) return null;
            second.copySeconds = seconds;
            return second;
        }

        /// <summary>
        /// Takes the result and the state of a successful second run (all fields of it), keeping this instance's own options and mesh; the stage
        /// times add up, the refinement time also gets extraSeconds (the remesh before the run)
        /// </summary>
        void Adopt(QuadRemesher second, DMesh3 caller, double extraSeconds)
        {
            double f = FieldSeconds, ps = PositionSeconds, e = ExtractSeconds, rs = RefinementSeconds, edge = TargetEdgeLength; int splits = RefinementSplits;
            bool retry = RemeshRetry, finer = RetryFinerScales, adapted = RetryAdaptedEdge, align = AlignCreases, ladder = RetryAlignCreases; double angleDeg = CreaseAngleDegrees; bool walls = RemeshedCopyKeepsWalls; double factor = sharedScale; CancellationToken own = ahead;
            foreach (System.Reflection.FieldInfo fi in typeof(QuadRemesher).GetFields(System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.NonPublic))
                fi.SetValue(this, fi.GetValue(second));
            Mesh = caller;
            TargetEdgeLength = edge;
            RemeshRetry = retry;
            RetryFinerScales = finer;
            RetryAdaptedEdge = adapted;
            AlignCreases = align; RetryAlignCreases = ladder; CreaseAngleDegrees = angleDeg;
            RemeshedCopyKeepsWalls = walls; sharedScale = factor; ahead = own;
            RefinementSplits = splits;
            FieldSeconds += f; PositionSeconds += ps; ExtractSeconds += e; RefinementSeconds = rs + extraSeconds;
        }

        /// <summary>
        /// The run of RetryAdaptedEdge: TargetEdgeLength replaced by twice the area-weighted 5th percentile of the wall thickness of the input, within [AdaptedEdgeFloor times the
        /// diagonal, TargetEdgeLength]; false (nothing of this instance changes) if the edge would not drop by more than 3 %, if the thickness cannot be computed, or if the run
        /// does not close as RemeshedRefusal judges it (the run has its own fallbacks and RetryFinerScales if set, no further adapted level)
        /// </summary>
        bool TryAdaptedRun(DMesh3 caller, Func<DPolyMesh, string> openOf)
        {
            double edge = AdaptedEdge(caller);
            if (!(edge > 0) || !(edge <= 0.97 * TargetEdgeLength)) return false;
            var second = (QuadRemesher)MemberwiseClone();
            second.TargetEdgeLength = edge;
            second.sharedScale = double.NaN;
            second.RetryAdaptedEdge = false;     // (no further level)
            second.RetryAlignCreases = false;     // (the crease ladder is the last tier of the top level only)
            second.ComputeCore();
            AdaptedRunProbe?.Invoke(second);
            if (second.Status != QuadRemeshStatus.Success || RemeshedRefusal(second.Result, caller, second.Result == null ? null : openOf(second.Result)) != null) return false;
            Adopt(second, caller, 0);
            AdaptedEdgeLength = edge;
            return true;
        }

        /// <summary> The runs of RetryAlignCreases (see there); false (nothing of this instance changes) if no rung closes </summary>
        bool TryAlignCreasesLadder(DMesh3 caller, Func<DPolyMesh, string> openOf)
        {
            if (AlignCreasesLadder == null) return false;
            foreach (double angle in AlignCreasesLadder) {
                if (!(angle > 0) || double.IsInfinity(angle)) continue;
                var second = (QuadRemesher)MemberwiseClone();
                second.AlignCreases = true;
                second.sharedScale = double.NaN;
                second.CreaseAngleDegrees = angle;
                second.RetryAlignCreases = false;     // (no further level)
                second.ComputeCore();
                AlignCreasesRunProbe?.Invoke(second, angle);
                if (second.Status != QuadRemeshStatus.Success || RemeshedRefusal(second.Result, caller, second.Result == null ? null : openOf(second.Result)) != null) continue;
                Adopt(second, caller, 0);
                AlignCreasesRung = angle;
                return true;
            }
            return false;
        }

        /// <summary> (tests) the feature angle of the remeshed copy of the retry on a remeshed copy: CreaseAngleDegrees with AlignCreases and FeaturePreservingRemeshedCopy, else -1 (plain copy) </summary>
        internal double RemeshedCopyFeatureAngle => FeaturePreservingRemeshedCopy && AlignCreases ? CreaseAngleDegrees : -1;

        /// <summary> (tests) called with the feature angle (-1: none) of the remeshed copy of the retry on a remeshed copy; null (default) changes nothing </summary>
        internal Action<double> RemeshedCopyAngleProbe;

        /// <summary> (tests) called with each run on a remeshed copy, and whether that copy keeps walls, before the result is judged, so that a test can replace the result; null (default) changes nothing </summary>
        internal Action<QuadRemesher, bool> RemeshedRunProbe;
        /// <summary> (tests) called with each remeshed copy (null: it could not be made) and whether it keeps walls; its return value is used instead; null (default) changes nothing </summary>
        internal Func<DMesh3, bool, DMesh3> RemeshedCopyProbe;

        /// <summary> (tests) called with the run of a rung of RetryAlignCreases and its angle before the result is judged, so that a test can replace the result; null (default) changes nothing </summary>
        internal Action<QuadRemesher, double> AlignCreasesRunProbe;

        /// <summary> (tests) called with the run of RetryAdaptedEdge before its result is judged, so that a test can replace the result of a run that succeeded; null (default) changes nothing </summary>
        internal Action<QuadRemesher> AdaptedRunProbe;

        /// <summary> (tests) called with a run of RetryFinerScales and its scale factor before the result is judged, so that a test can replace the result; null (default) changes nothing </summary>
        internal Action<QuadRemesher, double> FinerRunProbe;

        /// <summary> (tests) how often AdaptedEdge ran on this thread: once per Compute() that reaches the last resort, never in the runs it makes itself </summary>
        [ThreadStatic] internal static int AdaptedEdgeCalls;

        /// <summary> (tests) the adapted target edge of RetryAdaptedEdge for a mesh (see there), for the settings of this instance </summary>
        internal double AdaptedEdgeFor(DMesh3 mesh) => AdaptedEdge(mesh);

        /// <summary> the adapted target edge of RetryAdaptedEdge (see there); 0 if the wall thickness of the input cannot be computed or the floor is not positive and finite </summary>
        double AdaptedEdge(DMesh3 caller)
        {
            ++AdaptedEdgeCalls;
            if (!(AdaptedEdgeFloor > 0) || double.IsInfinity(AdaptedEdgeFloor)) return 0;
            DMesh3 copy = new DMesh3(caller);
            var wt = new MeshWallThickness(copy) { Method = MeshWallThickness.Methods.InscribedSphere, ComputeVertices = false };
            if (!wt.Compute()) return 0;
            var items = new List<KeyValuePair<double, double>>();      // (thickness, area)
            double total = 0;
            foreach (int t in copy.TriangleIndices()) {
                double th = wt.TriangleThickness[t];
                if (!(th > 0) || double.IsInfinity(th)) continue;
                double area = copy.GetTriArea(t);
                items.Add(new KeyValuePair<double, double>(th, area)); total += area;
            }
            if (items.Count == 0 || !(total > 0)) return 0;
            items.Sort((x, y) => { int c = x.Key.CompareTo(y.Key); return c != 0 ? c : x.Value.CompareTo(y.Value); });
            double acc = 0, p05 = items[items.Count - 1].Key;
            foreach (var it in items) { acc += it.Value; if (acc >= 0.05 * total) { p05 = it.Key; break; } }
            return Math.Min(TargetEdgeLength, Math.Max(AdaptedEdgeFloor * copy.GetBounds().DiagonalLength, 2.0 * p05));
        }

        /// <summary> The finer runs of RetryFinerScales: the first of 0.85 and 0.7 times TargetEdgeLength that closes with the input's Euler characteristic and component count is taken (see RemeshedRefusal); false: nothing of this instance changes </summary>
        bool TryFinerRun(DMesh3 caller, Func<DPolyMesh, string> openOf)
        {
            foreach (double scale in new[] { 0.85, 0.7 }) {
                var second = (QuadRemesher)MemberwiseClone();
                second.TargetEdgeLength = TargetEdgeLength * scale;
                second.RetryFinerScales = false;     // (no further level)
                second.sharedScale = double.NaN;
                second.RetryAdaptedEdge = false;     // (the last resort of the adapted edge comes after this one)
                second.RetryAlignCreases = false;     // (the crease ladder is the last tier of the top level only)
                second.FinerRunProbe = null;
                second.ComputeCore();
                FinerRunProbe?.Invoke(second, scale);
                if (second.Status != QuadRemeshStatus.Success || RemeshedRefusal(second.Result, caller, second.Result == null ? null : openOf(second.Result)) != null) continue;
                Adopt(second, caller, 0);
                FinerScale = scale;
                return true;
            }
            return false;
        }


        /// <summary>
        /// Euler characteristic of the triangles of mesh (counting only vertices incident to at least one edge, matching PolyMeshMetrics.EulerCharacteristic).
        /// </summary>
        internal static int UsedEulerCharacteristic(DMesh3 mesh)
        {
            int usedVertices = 0;
            foreach (int v in mesh.VertexIndices())
                if (mesh.GetVtxEdgeCount(v) > 0) ++usedVertices;
            return usedVertices - mesh.EdgeCount + mesh.TriangleCount;
        }

        /// <summary> Edge-connected triangle component count of mesh (via MeshConnectedComponents.FindConnectedT). </summary>
        internal static int ConnectedComponentCount(DMesh3 mesh)
        {
            var mcc = new MeshConnectedComponents(mesh);
            mcc.FindConnectedT();
            return mcc.Count;
        }

        /// <summary>
        /// Edge-connected face component count of a polygon mesh (skipping faces with fewer than 3 vertices or invalid/duplicate vertex ids,
        /// matching PolyMeshMetrics.Compute). Purely combinatorial, O(vertices + faces), deterministic and scale-invariant.
        /// </summary>
        internal static int ConnectedComponentCount(DPolyMesh mesh)
        {
            if (mesh == null || mesh.FaceCount == 0) return 0;
            int nf = mesh.FaceCount, nv = mesh.VertexCount;
            var faceVerts = new int[nf][];
            var edgeFaces = new Dictionary<long, List<int>>(Math.Min(nf, int.MaxValue / 2) * 2, EdgeKeyComparer.Instance);
            var vertexStamp = new int[nv];
            for (int f = 0; f < nf; ++f) {
                int[] fv = mesh.GetFace(f);
                if (fv.Length < 3) continue;
                bool ok = true;
                int stamp = f + 1;
                foreach (int v in fv) {
                    if (v < 0 || v >= nv || vertexStamp[v] == stamp) { ok = false; break; }
                    vertexStamp[v] = stamp;
                }
                if (!ok) continue;
                faceVerts[f] = fv;
                for (int k = 0; k < fv.Length; ++k) {
                    int a = fv[k], b = fv[(k + 1) % fv.Length];
                    long key = a < b ? (long)a * nv + b : (long)b * nv + a;
                    List<int> list;
                    if (!edgeFaces.TryGetValue(key, out list)) {
                        list = new List<int>(2);
                        edgeFaces[key] = list;
                    }
                    list.Add(f);
                }
            }
            var visited = new bool[nf];
            var stack = new Stack<int>();
            int components = 0;
            for (int seed = 0; seed < nf; ++seed) {
                if (visited[seed] || faceVerts[seed] == null) continue;
                ++components;
                visited[seed] = true;
                stack.Push(seed);
                while (stack.Count > 0) {
                    int f = stack.Pop();
                    int[] fv = faceVerts[f];
                    for (int k = 0; k < fv.Length; ++k) {
                        int a = fv[k], b = fv[(k + 1) % fv.Length];
                        long key = a < b ? (long)a * nv + b : (long)b * nv + a;
                        List<int> list = edgeFaces[key];
                        if (list.Count == 0) continue;
                        foreach (int nb in list) {
                            if (!visited[nb]) {
                                visited[nb] = true;
                                stack.Push(nb);
                            }
                        }
                        // every face incident to this edge is now visited, so clearing keeps total work O(V + F) even on k-way non-manifold edges
                        list.Clear();
                    }
                }
            }
            return components;
        }

        /// <summary>
        /// Why the closed result does not match the closed input's topology, or null if both Euler characteristic and edge-connected
        /// component count match (#2535). Pure integer topological invariants (no tolerance).
        /// </summary>
        internal static string TopologyRefusal(DPolyMesh result, DMesh3 caller)
        {
            if (result == null || result.FaceCount == 0) return "no result";
            return TopologyRefusal(result, caller, PolyMeshMetrics.Compute(result).EulerCharacteristic);
        }

        internal static string TopologyRefusal(DPolyMesh result, DMesh3 caller, int resultEuler)
        {
            return TopologyRefusal(result, caller, resultEuler, -1);
        }

        internal static string TopologyRefusal(DPolyMesh result, DMesh3 caller, int resultEuler, int expectedComps)
        {
            if (result == null || result.FaceCount == 0) return "no result";
            int expectedEuler = UsedEulerCharacteristic(caller);
            if (resultEuler != expectedEuler)
                return "Euler characteristic " + resultEuler + " instead of " + expectedEuler;
            int comps = ConnectedComponentCount(result);
            if (expectedComps < 0) expectedComps = ConnectedComponentCount(caller);
            if (comps != expectedComps)
                return comps + " connected components instead of " + expectedComps;
            return null;
        }

        /// <summary>
        /// Why the run on the remeshed copy is not taken, null if it is: no result, an open result (open: OpenReason of the polygons and their
        /// triangles), the Euler characteristic or connected-component count of the result is not the closed input's (a thin handle lost, a
        /// component dropped, or a part split/added), or the faces cover less than MinOpenCoverage of the input's area (measured on the input, not on the copy)
        /// </summary>
        internal static string RemeshedRefusal(DPolyMesh result, DMesh3 caller, string open)
        {
            if (result == null || result.FaceCount == 0) return "no result";
            if (open != null) return "open: " + open;
            string topo = TopologyRefusal(result, caller);
            if (topo != null) return topo;
            Coverage(result, caller, out double cover);
            if (!CoversEnough(cover)) return "coverage " + cover.ToString("F3", System.Globalization.CultureInfo.InvariantCulture);
            return null;
        }

        /// <summary>
        /// A closed manifold copy of the mesh remeshed to isotropic triangles of edge length maxEdge (Remesher, 20 passes, smoothing 0.5, normal
        /// flips prevented, projected onto the input: the input the stage 2 gates always had), or null if the mesh is not closed, the copy would
        /// exceed the size budget of RefinedCopy (4 times the input's triangles plus 250000, estimated at 8 triangles per maxEdge^2 of area) or the
        /// remeshed copy is not closed. Deterministic (parallel: smoothing and projection on several threads, which gives the same bits); the same at every 2^k scale up to the scaling, as Compute() runs on the
        /// normalized copy of the mesh. keepWalls: with Remesher.SeparateSweeps and KeepNarrowGaps, which keep walls thinner than maxEdge better (#3454).
        /// </summary>
        internal static DMesh3 RemeshedCopy(DMesh3 mesh, double maxEdge, double featureAngle = -1, bool keepWalls = false, bool parallel = false, CancellationToken cancel = default(CancellationToken))
        {
            if (!(maxEdge * maxEdge > 0) || double.IsInfinity(maxEdge * maxEdge) || !mesh.IsClosed()) return null;
            double area = 0;
            foreach (int t in mesh.TriangleIndices()) area += mesh.GetTriArea(t);
            if (!(mesh.TriangleCount + 8 * (area / (maxEdge * maxEdge)) <= 4.0 * mesh.TriangleCount + 250000)) return null;
            var work = new DMesh3(mesh);
            var rem = new Remesher(work) { SeparateSweeps = keepWalls, KeepNarrowGaps = keepWalls, GapRulesAtBends = false /* (as measured, #2229) */, SmoothSpeedT = 0.5, PreventNormalFlips = true, MinTriangleQuality = 0, EnableParallelSmooth = parallel, EnableParallelProjection = parallel };
            rem.SetProjectionTarget(MeshProjectionTarget.Auto(mesh));
            if (featureAngle > 0) MeshConstraintUtil.PreserveBoundaryAndFeatures(rem, featureAngle);
            rem.SetTargetEdgeLength(maxEdge);
            for (int k = 0; k < 20; ++k) {
                cancel.ThrowIfCancellationRequested();
                rem.BasicRemeshPass();
            }
            var result = new DMesh3(work, true);
            return result.TriangleCount > 0 && result.IsClosed() ? result : null;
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
            var sw = System.Diagnostics.Stopwatch.StartNew();
            CrossField cf = Field;
            if (cf == null && Shares) cf = shared.Field;
            if (cf == null) {
                cf = new CrossField(Mesh) { CurvatureAlignment = CurvatureAlignment, AlignCreases = AlignCreases || PreserveCreases, CreaseAngleDegrees = CreaseAngleDegrees };
                cf.Compute();
                FieldSeconds = sw.Elapsed.TotalSeconds;
                if (Shares) shared.Field = cf;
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
                CreaseAngleDegrees = CreaseAngleDegrees, ChunkSize = ChunkSize
            };
            if (SizeAdaptation != SizeAdaptationMode.Off || SizeFunction != null) {
                if (SizeAdaptation != SizeAdaptationMode.Off && SizeAdaptation != SizeAdaptationMode.Scale && SizeAdaptation != SizeAdaptationMode.ScaleAndRotation) return Fail(QuadRemeshStatus.InvalidInput, "unknown SizeAdaptation");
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
            }
            sw.Restart();
            ahead.ThrowIfCancellationRequested();
            Positions = pf;
            if (pf.Compute() != PositionFieldStatus.Success) return Fail(QuadRemeshStatus.PositionFieldFailed, pf.Error);
            PositionSeconds = sw.Elapsed.TotalSeconds; sw.Restart();
            ahead.ThrowIfCancellationRequested();
            Result = Extract(pf);
            ExtractSeconds = sw.Elapsed.TotalSeconds;
            if (Result.FaceCount == 0) { Result = null; return Fail(QuadRemeshStatus.NoFaces, "no face was extracted"); }
            if (PureQuads) {
                var rep = new QuadFlowRepair(Mesh, cf, pf, TargetEdgeLength) { SignPenalty = SignPenalty };
                PureQuadRepair = rep;
                PureQuadStatus = PureQuadFirstStatus = rep.Run();
                FlowSeconds = rep.FlowSeconds; RepairSeconds = rep.RepairSeconds;
                // the second attempt, only after a first one that is not Success and whose flow has fixed variables (a mesh with a boundary
                // or a failed setup has none and would fail the same way): the same repair with the fixed variables of the flow freed
                // (QuadFlowRepair.FreeFrozenEdges). It is used only if it is Success; otherwise everything reported is the first attempt's
                if (PureQuadRetry && PureQuadStatus != PureQuadStatus.Success && rep.FrozenEdges > 0) {
                    var second = new QuadFlowRepair(Mesh, cf, pf, TargetEdgeLength) { SignPenalty = SignPenalty, FreeFrozenEdges = true };
                    PureQuadRetried = true;
                    PureQuadStatus secondStatus = second.Run();
                    FlowSeconds += second.FlowSeconds; RepairSeconds += second.RepairSeconds;
                    if (secondStatus == PureQuadStatus.Success) { rep = second; PureQuadRepair = second; PureQuadStatus = secondStatus; }
                }
                InvertedTriangles = rep.InvertedTriangles; FlippedQuads = rep.FlippedQuads;
                PureQuadAreaRatio = rep.AreaRatio; PureQuadAreaRatioAfterFlow = rep.AreaRatioAfterFlow;
                if (PureQuadStatus == PureQuadStatus.Success) Result = rep.Result;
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

        internal sealed class PolyGraph
        {
            public List<Vector3d> Pos = new List<Vector3d>();
            public List<Vector3d> Nrm = new List<Vector3d>();
            public List<List<int>> Adj = new List<List<int>>();
            public List<byte> Kind = new List<byte>();      // 0 interior, 1 boundary or crease, 2 corner
            public List<double> Spc = new List<double>();   // the lattice spacing factor of the vertex (1: uniform spacing; the size field of SizeAdaptation)
            public int Add(Vector3d p, Vector3d n, byte kind) { Pos.Add(p); Nrm.Add(n); Adj.Add(new List<int>()); Kind.Add(kind); Spc.Add(1.0); return Pos.Count - 1; }
            public bool Has(int a, int b) { return Adj[a].Contains(b); }
            public void Link(int a, int b) { if (a == b || Adj[a].Contains(b)) return; Adj[a].Add(b); Adj[b].Add(a); }
            public void Unlink(int a, int b) { Adj[a].Remove(b); Adj[b].Remove(a); }
        }

        static int Find(int[] p, int x) { while (p[x] != x) { p[x] = p[p[x]]; x = p[x]; } return x; }

        DPolyMesh Extract(PositionField pf)
        {
            PositionField.Level L = pf.L0;
            int n = L.N;
            int[] uf = new int[n];
            for (int i = 0; i < n; ++i) uf[i] = i;
            var unitA = new List<int>(); var unitB = new List<int>();
            for (int i = 0; i < n; ++i)
                for (int k = L.AS[i]; k < L.AS[i + 1]; ++k) {
                    int j = L.AJ[k];
                    if (j < i) continue;
                    int dq, dt; double mismatch;
                    pf.SlotOffset(i, k, out dq, out dt, out mismatch);
                    if (mismatch > MismatchLimit) continue;
                    if (dq == 0 && dt == 0) { int ri = Find(uf, i), rj = Find(uf, j); if (ri != rj) uf[Math.Max(ri, rj)] = Math.Min(ri, rj); }
                    else if (Math.Abs(dq) + Math.Abs(dt) == 1) { unitA.Add(i); unitB.Add(j); }
                }
            var g = new PolyGraph();
            int[] id = new int[n];
            for (int i = 0; i < n; ++i) id[i] = -1;
            // a cluster is at the mean lattice point of its members; the members of the highest kind decide (a corner of the boundary
            // is a lattice point itself, a boundary vertex is on its lattice line: interior members must not pull them off)
            var sumP = new List<Vector3d>(); var sumN = new List<Vector3d>(); var cnt = new List<int>(); var kinds = new List<byte>(); var sumSpc = new List<double>();
            for (int pass = 0; pass < 2; ++pass)
                for (int i = 0; i < n; ++i) {
                    int r = Find(uf, i);
                    if (pass == 0) {
                        if (id[r] < 0) { id[r] = sumP.Count; sumP.Add(Vector3d.Zero); sumN.Add(Vector3d.Zero); cnt.Add(0); kinds.Add(0); sumSpc.Add(0); }
                        int c0 = id[r];
                        if (!PreserveCreases) sumN[c0] += L.Nrm[i];
                        if (L.Kind[i] > kinds[c0]) kinds[c0] = L.Kind[i];
                    } else {
                        int c = id[r];
                        if (L.Kind[i] != kinds[c]) continue;
                        if (PreserveCreases) sumN[c] += L.Nrm[i];
                        sumP[c] += pf.Origins[i]; cnt[c]++; sumSpc[c] += L.Sc == null ? 1.0 : L.Sc[i];
                    }
                }
            for (int c = 0; c < sumP.Count; ++c) {
                Vector3d nn = sumN[c]; double nl = nn.Length;
                int gi = g.Add(sumP[c] / cnt[c], nl > 0 ? nn / nl : sumN[c], kinds[c]);
                if (L.Sc != null) g.Spc[gi] = sumSpc[c] / cnt[c];
            }
            for (int u = 0; u < unitA.Count; ++u) {
                int a = id[Find(uf, unitA[u])], b = id[Find(uf, unitB[u])];
                if (a != b) g.Link(a, b);
            }
            // (test hook, #2354: the graph as linked, with the cluster of every level 0 vertex; the checker of the extraction invariants)
            if (ExtractionProbe != null) { var clusterOf = new int[n]; for (int i = 0; i < n; ++i) clusterOf[i] = id[Find(uf, i)]; ExtractionProbe("linked", g, pf, clusterOf); }
            CollapsedEdges = 0; RemovedValence2 = 0;
            if (Cleanup) CleanupGraph(g, pf.TargetEdgeLength, CollapseLength, out CollapsedEdges, out RemovedValence2, PreserveCreases);
            int dropped;
            // ("traced": after the cleanup, before the faces; with PreserveCreases also before the crease snap and repair below, so the probe sees
            // the graph BuildWithCreaseRepair starts from)
            if (ExtractionProbe != null) ExtractionProbe("traced", g, pf, null);
            if (PreserveCreases) {
                // issue #1452: the lattice graph does not follow the creases exactly (see CreaseIndex): the crease vertices are moved onto
                // them, the links along each crease are made to join consecutive vertices only, and an edge along a curved crease that
                // is too long for the curve is split at the crease
                var creases = new CreaseIndex(Mesh, CreaseAngleDegrees, CornerAngleDegrees, pf.TargetEdgeLength);
                if (creases.Count > 0) return BuildWithCreaseRepair(g, creases, MaxFaceSides, out DroppedFaces, planarize: !SkipCrossingRepair);
            }
            DPolyMesh poly = BuildFaces(g, MaxFaceSides, out dropped);
            PolyGraph repaired = g;
            if (dropped > 0 && !SkipCrossingRepair) poly = TryPlanarize(g, MaxFaceSides, poly, ref dropped, out repaired);     // (g is pruned by BuildFaces: the same edges)
            // the surface directions are applied to the graph the faces come from (the planarized one if the crossing repair was kept), so both repairs combine
            if (dropped > 0 && !SkipCrossingRepair && !SkipSurfaceRepair) poly = SurfaceRotationRepair(repaired, Mesh, MaxFaceSides, poly, ref dropped);
            DroppedFaces = dropped;
            return poly;
        }

        // ---- creases (PreserveCreases, issue #1452)

        /// <summary> the fraction of the faces that the crease repair may split at most (each split turns two quads into pentagons) </summary>
        internal const double CreaseSplitBudget = 0.03;

        /// <summary>
        /// BuildFaces after the crease repair of CreaseIndex (snap, links, splits). The repair can merge two faces above maxSides (a removed
        /// chord) or a split can grow one above it; each step is kept only if it drops no more faces than the result before it (the plain graph
        /// first), else the result before it stays. At most CreaseSplitBudget of the faces are split, the farthest edges first, so a result with
        /// 90 % quads keeps 84 % and more (up to 6 % of the faces become pentagons).
        /// </summary>
        /// <summary> (tests) off: the crossing edges of the graph are not repaired (#1674) </summary>
        internal bool SkipCrossingRepair;
        /// <summary>Test switch: no surface-direction repair of the neighbour order at folds (see <see cref="SurfaceRotationRepair"/>); <see cref="SkipCrossingRepair"/> = true switches it off too.</summary>
        internal bool SkipSurfaceRepair;
        // bounds of the surface-direction repair (issue 1689), worst case measured on the 72 shape sweep in the tests: a path of at most
        // SurfaceMaxTriangles triangles per neighbour, a Dijkstra that expands at most SurfaceMaxExpanded triangles; only loops of up to SurfaceMaxLoop
        // vertices are repaired (the figure-8 loops measured are 7 to 12 long; the outer loop of an open input is long and always dropped) and at most
        // SurfaceMaxVertices vertices on them (an input with many folds: the repair is skipped, the cost stays bounded)
        const int SurfaceMaxTriangles = 24, SurfaceMaxExpanded = 400, SurfaceMaxLoop = 32, SurfaceMaxVertices = 256, SurfaceMaxCrossingVertices = 32;

        // The angle at p of the direction towards q along the surface of mesh: the triangles of a shortest triangle path (by centroid
        // distances) from the triangle nearest p to the one nearest q are unfolded into the plane of the first, counter-clockwise about its
        // normal; NaN if there is no path within the bounds. Unlike the tangent plane of one vertex normal this is the same for both ends of a link
        // at a fold, so the rotation systems of the vertices agree there (the cause of the figure-8 loops of 1689).

        internal static double SurfaceAngle(DMesh3 mesh, DMeshAABBTree3 tree, int tp, Vector3d p, Vector3d q, int maxTris = SurfaceMaxTriangles)
        {
            Vector2d dv = SurfaceVector(mesh, tree, tp, p, q, maxTris);
            if (double.IsNaN(dv.x) || dv.LengthSquared == 0) return double.NaN;
            return CoreMath.Atan2(dv.y, dv.x);
        }

        /// <summary> the vector from p to q in the chart of the unfolded strip (see SurfaceAngle); NaN components if there is none </summary>
        internal static Vector2d SurfaceVector(DMesh3 mesh, DMeshAABBTree3 tree, int tp, Vector3d p, Vector3d q, int maxTris = SurfaceMaxTriangles)
        {
            Vector2d none = new Vector2d(double.NaN, double.NaN);
            int tq = tree.FindNearestTriangle(q);
            if (tp < 0 || tq < 0) return none;
            var prev = new Dictionary<int, int>(); var dist = new Dictionary<int, double>(); var done = new HashSet<int>();
            var open = new MeshChartSegmentation.GrowHeap(64); dist[tp] = 0; open.Push(0, tp, 0); prev[tp] = -1;   // (ordered by (distance, triangle), as the SortedSet<(double, int)> it replaces)
            int expanded = 0;
            double d; int tc, unusedChart;
            while (open.Pop(out d, out tc, out unusedChart)) {
                if (!done.Add(tc)) continue;
                if (tc == tq) break;
                if (++expanded > SurfaceMaxExpanded) return none;
                Vector3d ct = mesh.GetTriCentroid(tc);
                Index3i nbs = mesh.GetTriNeighbourTris(tc);
                for (int i = 0; i < 3; ++i) {
                    int nb = nbs[i];
                    if (nb < 0 || done.Contains(nb)) continue;
                    double nd = d + (mesh.GetTriCentroid(nb) - ct).Length;
                    double od;
                    if (!dist.TryGetValue(nb, out od) || nd < od) { dist[nb] = nd; prev[nb] = tc; open.Push(nd, nb, 0); }
                }
            }
            if (!done.Contains(tq)) return none;
            var path = new List<int>(); for (int t = tq; t >= 0; t = prev[t]) path.Add(t); path.Reverse();
            if (path.Count > maxTris) return none;
            var pos2 = new Dictionary<int, Vector2d>();
            Index3i t0 = mesh.GetTriangle(path[0]);
            Vector3d a3 = mesh.GetVertex(t0.a), b3 = mesh.GetVertex(t0.b), c3 = mesh.GetVertex(t0.c);
            // (Normalize(0), not Normalized: the cross product scales with length squared, and Normalized zeroes a vector shorter than 2.2e-16)
            Vector3d e1 = b3 - a3, n = (b3 - a3).Cross(c3 - a3);
            e1.Normalize(0); n.Normalize(0);
            Vector3d e2 = n.Cross(e1);
            pos2[t0.a] = Vector2d.Zero; pos2[t0.b] = new Vector2d((b3 - a3).Dot(e1), (b3 - a3).Dot(e2)); pos2[t0.c] = new Vector2d((c3 - a3).Dot(e1), (c3 - a3).Dot(e2));
            Vector2d p2 = Bary(path[0], p);        // (before the other triangles are placed: a vertex of the first triangle can be placed again)
            for (int k = 1; k < path.Count; ++k) {
                Index3i tprev = mesh.GetTriangle(path[k - 1]), tcur = mesh.GetTriangle(path[k]);
                int pv = -1, qv = -1, rv = -1, sv = -1;
                for (int i = 0; i < 3; ++i) { if (tcur[i] == tprev.a || tcur[i] == tprev.b || tcur[i] == tprev.c) { if (pv < 0) pv = tcur[i]; else qv = tcur[i]; } else rv = tcur[i]; }
                for (int i = 0; i < 3; ++i) if (tprev[i] != pv && tprev[i] != qv) sv = tprev[i];
                if (pv < 0 || qv < 0 || rv < 0 || sv < 0) return none;
                Vector2d P = pos2[pv], Q = pos2[qv], S = pos2[sv];
                double lpr = (mesh.GetVertex(pv) - mesh.GetVertex(rv)).Length, lqr = (mesh.GetVertex(qv) - mesh.GetVertex(rv)).Length;
                Vector2d pq = Q - P; double dd = pq.Length; if (dd == 0) return none;
                double x = (lpr * lpr - lqr * lqr + dd * dd) / (2 * dd); double y2 = lpr * lpr - x * x; double y = y2 > 0 ? Math.Sqrt(y2) : 0;
                Vector2d ex = pq / dd, ey = new Vector2d(-ex.y, ex.x);
                double side = Math.Sign(ex.x * (S - P).y - ex.y * (S - P).x);
                if (side == 0) return none;                  // a degenerate triangle: no side to unfold to
                pos2[rv] = P + x * ex + (side > 0 ? -y : y) * ey;
            }
            Vector2d Bary(int tid, Vector3d pt)
            {
                var dq = MeshQueries.TriangleDistance(mesh, tid, pt); Vector3d bc = dq.TriangleBaryCoords; Index3i tt = mesh.GetTriangle(tid);
                return bc.x * pos2[tt.a] + bc.y * pos2[tt.b] + bc.z * pos2[tt.c];
            }
            Vector2d q2 = Bary(path[path.Count - 1], q);
            return q2 - p2;
        }

        // Rebuilds the faces of g with the neighbour order from surface directions at the vertices of the loops that BuildFaces drops for
        // their length (up to SurfaceMaxLoop) or a repeated vertex, and keeps the result only if it drops strictly fewer faces, has no more boundary
        // edges and no face with a repeated vertex (one pass: more rounds changed none of the default configurations of the tests); nothing is
        // changed if no face is dropped, or if a vertex has a neighbour that cannot be reached within the bounds (its order stays).
        internal static DPolyMesh SurfaceRotationRepair(PolyGraph g, DMesh3 mesh, int maxSides, DPolyMesh current, ref int dropped)
        {
            if (dropped <= 0) return current;
            HashSet<int> bad = BadLoopVertices(CopyGraph(g), maxSides, null, SurfaceMaxLoop);
            if (!SurfaceRepairApplies(bad.Count)) return current;
            var tree = new DMeshAABBTree3(mesh, true);
            Dictionary<int, int[]> rot = SurfaceRotations(g, mesh, bad, tree);
            if (rot.Count == 0) return current;
            int originalBoundary = BoundaryEdgeCount(current);
            DPolyMesh best = current; int bestDropped = dropped;
            int d; DPolyMesh r = BuildFaces(CopyGraph(g), maxSides, out d, rot, SurfaceRescue(g, mesh, tree));
            if (SurfaceRebuildAccepted(r, d, bestDropped, originalBoundary)) { best = r; bestDropped = d; }
            if (bestDropped > 0) {
                // loops that are still bad with the surface orders: two links of them that cross each other on the surface (not in space: they may pass a fold apart)
                var removed = SurfaceCrossings(g, mesh, tree, StillBadVertices(g, maxSides, rot));
                if (removed.Count > 0) {
                    DPolyMesh r2 = RebuildWithoutLinks(g, removed, mesh, tree, maxSides, rot, out d);
                    if (SurfaceRebuildAccepted(r2, d, bestDropped, originalBoundary)) { best = r2; bestDropped = d; }
                }
            }
            dropped = bestDropped;
            return best;
        }

        /// <summary> the rescue of BuildFaces for the faces of the graph: a loop whose surface angles say that it is a face </summary>
        static Func<int[], bool> SurfaceRescue(PolyGraph g, DMesh3 mesh, DMeshAABBTree3 tree)
        {
            return loop => SurfaceFaceDeviation(g, mesh, tree, loop) <= SurfaceSliverTolerance;
        }

        /// <summary> a rebuild is kept if it drops strictly fewer faces than the best so far, has no face with a repeated vertex and no more boundary edges than the result the repair started from </summary>
        internal static bool SurfaceRebuildAccepted(DPolyMesh rebuilt, int rebuiltDropped, int bestDropped, int originalBoundary)
        {
            return rebuiltDropped < bestDropped && HasNoRepeatedVertex(rebuilt) && BoundaryEdgeCount(rebuilt) <= originalBoundary;
        }

        /// <summary> the vertices of the loops that are still bad when the neighbours of the vertices with an entry in rot are ordered by it </summary>
        internal static HashSet<int> StillBadVertices(PolyGraph g, int maxSides, Dictionary<int, int[]> rot)
        {
            return BadLoopVertices(CopyGraph(g), maxSides, rot, SurfaceMaxLoop);
        }

        /// <summary>
        /// The faces of a copy of g without the links, with the surface orders of rot where the vertex kept its neighbours and recomputed ones (an entry of rot for an end of a removed
        /// link would not fit its new neighbours: it is removed, and the vertex gets none if a direction cannot be found), and the rescue of the surface repair.
        /// </summary>
        internal static DPolyMesh RebuildWithoutLinks(PolyGraph g, IList<Tuple<int, int>> links, DMesh3 mesh, DMeshAABBTree3 tree, int maxSides, Dictionary<int, int[]> rot, out int dropped)
        {
            PolyGraph c = CopyGraph(g);
            foreach (var e in links) c.Unlink(e.Item1, e.Item2);
            var ends = links.SelectMany(e => new[] { e.Item1, e.Item2 }).Distinct().OrderBy(x => x).ToList();
            var rot2 = RotationsAfterRemoval(c, ends, mesh, tree, rot);
            return BuildFaces(CopyGraph(c), maxSides, out dropped, rot2, SurfaceRescue(c, mesh, tree));
        }

        /// <summary> rot without the entries of the vertices (the ends of removed links) and with the surface orders of their remaining neighbours in g </summary>
        internal static Dictionary<int, int[]> RotationsAfterRemoval(PolyGraph g, IList<int> ends, DMesh3 mesh, DMeshAABBTree3 tree, Dictionary<int, int[]> rot)
        {
            var rot2 = new Dictionary<int, int[]>(rot);
            foreach (int v in ends) rot2.Remove(v);
            foreach (var kv in SurfaceRotations(g, mesh, ends, tree)) rot2[kv.Key] = kv.Value;
            return rot2;
        }

        /// <summary>
        /// The links among those at the vertices that cross another one on the surface: both are drawn in the chart of the strip of triangles from the first end of one (the
        /// vertices with the lower number), and cross there properly. The pairs are taken longest link first: the longer link of a pair goes (the one with the lower numbers on a tie), none that
        /// joins two boundary or crease vertices (a chain link, as in RemoveCrossings), and a pair of which a link is gone already is not looked at again. At most SurfaceMaxCrossingVertices
        /// vertices are looked at.
        /// </summary>
        internal static List<Tuple<int, int>> SurfaceCrossings(PolyGraph g, DMesh3 mesh, DMeshAABBTree3 tree, IEnumerable<int> vertices)
        {
            var result = new List<Tuple<int, int>>();
            var vs = vertices.Distinct().OrderBy(x => x).ToList();
            if (vs.Count == 0 || vs.Count > SurfaceMaxCrossingVertices) return result;
            var edges = new List<Tuple<int, int>>(); var seen = new HashSet<long>(EdgeKeyComparer.Instance);
            foreach (int v in vs) foreach (int w in g.Adj[v]) { int a = Math.Min(v, w), b = Math.Max(v, w); if (seen.Add(((long)a << 32) | (uint)b)) edges.Add(Tuple.Create(a, b)); }
            var len = edges.Select(e => (g.Pos[e.Item1] - g.Pos[e.Item2]).Length).ToList();
            var chart = new Dictionary<long, Vector2d>(EdgeKeyComparer.Instance);      // (a, x) -> the vector from a to x in the chart of a
            var start = new Dictionary<int, int>();
            Vector2d Vec(int a, int x)
            {
                long key = ((long)a << 32) | (uint)x; Vector2d v;
                if (chart.TryGetValue(key, out v)) return v;
                int tp; if (!start.TryGetValue(a, out tp)) { tp = tree.FindNearestTriangle(g.Pos[a]); start[a] = tp; }
                return chart[key] = SurfaceVector(mesh, tree, tp, g.Pos[a], g.Pos[x]);
            }
            var pairs = new List<int[]>();
            for (int i = 0; i < edges.Count; ++i)
                for (int j = i + 1; j < edges.Count; ++j) {
                    int a = edges[i].Item1, b = edges[i].Item2, c = edges[j].Item1, d = edges[j].Item2;
                    if (a == c || a == d || b == c || b == d) continue;
                    // (chord distance: the links of one patch of the surface are close)
                    if ((g.Pos[a] - g.Pos[c]).Length > 3 * Math.Max(len[i], len[j])) continue;
                    Vector2d vb = Vec(a, b), vc = Vec(a, c), vd = Vec(a, d);
                    if (double.IsNaN(vb.x) || double.IsNaN(vc.x) || double.IsNaN(vd.x)) continue;
                    if (ChartSegmentsCross(Vector2d.Zero, vb, vc, vd)) pairs.Add(new[] { i, j });
                }
            // the longest first (of a pair its longer link), ties by the numbers
            pairs.Sort((p, q) => {
                double lp = Math.Max(len[p[0]], len[p[1]]), lq = Math.Max(len[q[0]], len[q[1]]);
                int c = lq.CompareTo(lp); if (c != 0) return c;
                c = p[0].CompareTo(q[0]); return c != 0 ? c : p[1].CompareTo(q[1]);
            });
            var gone = new HashSet<int>();
            foreach (var pr in pairs) {
                int i = pr[0], j = pr[1];
                if (gone.Contains(i) || gone.Contains(j)) continue;
                int drop = len[i] > len[j] ? i : len[j] > len[i] ? j : i, keep = drop == i ? j : i;     // the longer; on a tie the first (lower numbers)
                if (IsChainLink(g, edges[drop].Item1, edges[drop].Item2)) { if (IsChainLink(g, edges[keep].Item1, edges[keep].Item2)) continue; drop = keep; }
                gone.Add(drop); result.Add(edges[drop]);
            }
            return result;
        }

        static bool ChartSegmentsCross(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            double o1 = Cross2(b - a, c - a), o2 = Cross2(b - a, d - a), o3 = Cross2(d - c, a - c), o4 = Cross2(d - c, b - c);
            return (o1 > 0 && o2 < 0 || o1 < 0 && o2 > 0) && (o3 > 0 && o4 < 0 || o3 < 0 && o4 > 0);
        }

        static double Cross2(Vector2d u, Vector2d v) { return u.x * v.y - u.y * v.x; }

        /// <summary> the neighbours of each of the vertices ordered by their direction along the surface; a vertex with a neighbour out of reach has no entry </summary>
        internal static Dictionary<int, int[]> SurfaceRotations(PolyGraph g, DMesh3 mesh, IEnumerable<int> vertices, DMeshAABBTree3 tree = null)
        {
            if (tree == null) tree = new DMeshAABBTree3(mesh, true);
            var rot = new Dictionary<int, int[]>();
            foreach (int v in vertices) {
                var nb = g.Adj[v]; var keys = new double[nb.Count]; var ids = nb.ToArray(); bool ok = true;
                int tp = tree.FindNearestTriangle(g.Pos[v]);
                for (int i = 0; i < ids.Length; ++i) { keys[i] = SurfaceAngle(mesh, tree, tp, g.Pos[v], g.Pos[ids[i]]); if (double.IsNaN(keys[i])) { ok = false; break; } }
                if (!ok) continue;
                Array.Sort(keys, ids); rot[v] = ids;
            }
            return rot;
        }

        /// <summary>
        /// The surface angle sum of a rescued face may be this far (radians) from (k - 2) pi. The sums of the 5 slivers of the 72 default configurations of the tests (gear 14, 16, 27,
        /// l-profile 35, 60) are 0 or about 1e-13 degrees from it (the faces are flat enough at their size); a sum across the cone of a corner is off by its angle defect (tens of
        /// degrees) and an inverted loop by 4 pi, so 1 degree is a margin of more than 1e12 against the data and well below any corner.
        /// </summary>
        internal const double SurfaceSliverTolerance = Math.PI / 180;

        /// <summary>
        /// How far the loop is from a face of the surface: the interior angles on its left (the side of a face of the traced loops), each from the surface directions to its
        /// previous and next vertex, add up to (k - 2) pi for a face and to (k + 2) pi for the same loop traced the other way round (the outer loop of a patch, an inverted face);
        /// this is the difference to (k - 2) pi (the turning number of the loop: it does not tell an embedded loop from one that winds twice). Two checks of the embedding come with it:
        /// no vertex twice and no two sides that cross properly in the chart (<see cref="IsSimpleInChart"/>: touching sides or a vertex on a side are not looked at), and no other link of a
        /// corner vertex strictly inside the wedge of its interior angle (a link of another vertex into the face is not looked at).
        /// Infinity if it is not, or if a direction cannot be found.
        /// </summary>
        internal static double SurfaceFaceDeviation(PolyGraph g, DMesh3 mesh, DMeshAABBTree3 tree, int[] loop)
        {
            int k = loop.Length;
            if (k < 3) return double.PositiveInfinity;
            for (int i = 0; i < k; ++i) for (int j = i + 1; j < k; ++j) if (loop[i] == loop[j]) return double.PositiveInfinity;
            if (!IsSimpleInChart(g, mesh, tree, loop)) return double.PositiveInfinity;
            double sum = 0;
            for (int i = 0; i < k; ++i) {
                int v = loop[i], prev = loop[(i + k - 1) % k], next = loop[(i + 1) % k];
                int tp = tree.FindNearestTriangle(g.Pos[v]);
                double an = SurfaceAngle(mesh, tree, tp, g.Pos[v], g.Pos[next]), ap = SurfaceAngle(mesh, tree, tp, g.Pos[v], g.Pos[prev]);
                if (double.IsNaN(an) || double.IsNaN(ap)) return double.PositiveInfinity;
                double ia = (ap - an) % (2 * Math.PI); if (ia < 0) ia += 2 * Math.PI;
                sum += ia;
                // a link of the vertex inside the wedge of the face (strictly between the sides to next and to prev) would run through the face
                foreach (int w in g.Adj[v]) {
                    if (w == prev || w == next) continue;
                    double aw = SurfaceAngle(mesh, tree, tp, g.Pos[v], g.Pos[w]);
                    if (double.IsNaN(aw)) continue;
                    double rel = (aw - an) % (2 * Math.PI); if (rel < 0) rel += 2 * Math.PI;
                    if (rel > 1e-9 && rel < ia - 1e-9) return double.PositiveInfinity;
                }
            }
            return Math.Abs(sum - (k - 2) * Math.PI);
        }

        /// <summary>
        /// The loop drawn in the chart of the strips of triangles from its first vertex (the vector to each of the others, see SurfaceVector) has no two sides that cross; false if a
        /// vertex is out of reach. A triangle is always simple.
        /// </summary>
        internal static bool IsSimpleInChart(PolyGraph g, DMesh3 mesh, DMeshAABBTree3 tree, int[] loop)
        {
            int k = loop.Length;
            if (k <= 3) return true;
            int tp = tree.FindNearestTriangle(g.Pos[loop[0]]);
            var pos = new Vector2d[k]; pos[0] = Vector2d.Zero;
            for (int i = 1; i < k; ++i) { pos[i] = SurfaceVector(mesh, tree, tp, g.Pos[loop[0]], g.Pos[loop[i]]); if (double.IsNaN(pos[i].x)) return false; }
            for (int i = 0; i < k; ++i) for (int j = i + 2; j < k; ++j) {
                if (i == 0 && j == k - 1) continue;
                if (ChartSegmentsCross(pos[i], pos[(i + 1) % k], pos[j], pos[(j + 1) % k])) return false;
            }
            return true;
        }

        /// <summary> the repair works on some bad vertices, but not on more than SurfaceMaxVertices (an input with many folds: the cost stays bounded) </summary>
        internal static bool SurfaceRepairApplies(int badVertices) { return badVertices > 0 && badVertices <= SurfaceMaxVertices; }

        internal static bool HasNoRepeatedVertex(DPolyMesh m)
        {
            for (int f = 0; f < m.FaceCount; ++f) {
                int a = m.FaceOffsets[f], b = m.FaceOffsets[f + 1];
                for (int i = a; i < b; ++i) for (int j = i + 1; j < b; ++j) if (m.FaceIndices[i] == m.FaceIndices[j]) return false;
            }
            return true;
        }

        /// <summary> the number of edges that belong to one face only </summary>
        internal static int BoundaryEdgeCount(DPolyMesh m)
        {
            var count = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            for (int f = 0; f < m.FaceCount; ++f) {
                int a = m.FaceOffsets[f], b = m.FaceOffsets[f + 1];
                for (int i = a; i < b; ++i) {
                    int u = m.FaceIndices[i], v = m.FaceIndices[i + 1 < b ? i + 1 : a];
                    long key = u < v ? ((long)u << 32) | (uint)v : ((long)v << 32) | (uint)u;
                    int c; count.TryGetValue(key, out c); count[key] = c + 1;
                }
            }
            return count.Values.Count(c => c == 1);
        }

        /// <summary>
        /// The vertices of the loops that BuildFaces drops for their length (more than maxSides, up to maxLoop) or because they visit a vertex twice, traced with the neighbour
        /// orders of the tangent planes (those of rot instead, where it has an entry). A long loop without a repeated vertex whose
        /// vertices all lie on the boundary of the input or on a crease (Kind above 0: the outer loop of an open input, a hole) is no figure of eight and is left out, so the repair of an open input does not
        /// run for its boundary; a loop with a repeated vertex is a figure of eight wherever it is.
        /// </summary>
        internal static HashSet<int> BadLoopVertices(PolyGraph g, int maxSides, Dictionary<int, int[]> rot, int maxLoop = int.MaxValue)
        {
            PruneDangling(g);
            int nv = g.Pos.Count; var order = new int[nv][];
            for (int k = 0; k < nv; ++k) {
                List<int> nb = g.Adj[k];
                if (nb.Count == 0) { order[k] = new int[0]; continue; }
                Vector3d nk = g.Nrm[k];
                Vector3d d0 = g.Pos[nb[0]] - g.Pos[k]; Vector3d e = d0 - d0.Dot(nk) * nk; double el = e.Length; if (el > 0) e /= el;
                Vector3d b = nk.Cross(e); var keys = new double[nb.Count]; var ids = nb.ToArray();
                for (int u = 0; u < ids.Length; ++u) { Vector3d d = g.Pos[ids[u]] - g.Pos[k]; keys[u] = CoreMath.Atan2(d.Dot(b), d.Dot(e)); }
                Array.Sort(keys, ids); order[k] = ids;
            }
            if (rot != null) foreach (var kv in rot) if (kv.Key < nv && kv.Value.Length == order[kv.Key].Length) order[kv.Key] = kv.Value;
            var res = new HashSet<int>();
            var used = new bool[nv][]; for (int k = 0; k < nv; ++k) used[k] = new bool[order[k].Length];
            for (int u = 0; u < nv; ++u)
                for (int s0 = 0; s0 < order[u].Length; ++s0) {
                    if (used[u][s0]) continue;
                    var face = new List<int>(); int a = u, sa = s0;
                    while (!used[a][sa]) { used[a][sa] = true; face.Add(a); int bb = order[a][sa]; int r = Array.IndexOf(order[bb], a); int sb = (r - 1 + order[bb].Length) % order[bb].Length; a = bb; sa = sb; if (face.Count > 4 * maxSides + 64) break; }
                    if (a != u || sa != s0 || face.Count > maxLoop) continue;
                    bool repeated = new HashSet<int>(face).Count < face.Count, longLoop = face.Count > maxSides;
                    if (longLoop && !repeated && face.All(v => g.Kind[v] >= 1)) continue;       // (the outer loop of an open input, a hole)
                    if (longLoop || repeated) foreach (int v in face) res.Add(v);
                }
            return res;
        }

        internal static DPolyMesh BuildWithCreaseRepair(PolyGraph g, CreaseIndex creases, int maxSides, out int droppedFaces, double splitBudget = CreaseSplitBudget, bool planarize = true)
        {
            PolyGraph plainGraph = CopyGraph(g);
            creases.Snap(g);
            creases.RepairLinks(g);
            int droppedRepaired, droppedPlain;
            DPolyMesh repaired = BuildFaces(g, maxSides, out droppedRepaired);
            DPolyMesh plain = BuildFaces(plainGraph, maxSides, out droppedPlain);
            DPolyMesh result; PolyGraph resultGraph;
            // (the graphs the faces were built from, for the repair of crossing edges below: BuildFaces only prunes dangling edges from them; the repaired graph is copied before the splits change it, if it dropped a face)
            PolyGraph repairedGraph = null;
            if (droppedRepaired > droppedPlain) { droppedFaces = droppedPlain; result = plain; resultGraph = plainGraph; }
            else {
                droppedFaces = droppedRepaired; result = repaired; resultGraph = repairedGraph = droppedRepaired > 0 && planarize ? CopyGraph(g) : g;
                if (creases.SplitLongEdges(g, (int)(splitBudget * repaired.FaceCount))) {
                    int droppedRefined;
                    DPolyMesh refined = BuildFaces(g, maxSides, out droppedRefined);
                    if (droppedRefined <= droppedRepaired) { droppedFaces = droppedRefined; result = refined; resultGraph = g; }
                }
            }
            // an input without a hole must not get one: edges that cross each other make the faces of the extraction fold (issue #1674)
            if (planarize && droppedFaces > 0) {
                // the chosen graph first, then the graphs of the other results, if they are not the one tried (the splits changed g after the repaired result was built)
                result = TryPlanarize(CandidateGraphs(resultGraph, repairedGraph, g, plainGraph), maxSides, result, ref droppedFaces);
            }
            return result;
        }

        /// <summary>
        /// The graphs whose crossing edges are repaired, in order: the one the result was built from, then the repaired graph (null: it was not copied;
        /// the same as the graph the splits changed, g: it is not the state the repaired result was built from) and the plain graph, each if it is not one
        /// of those before it.
        /// </summary>
        internal static List<PolyGraph> CandidateGraphs(PolyGraph resultGraph, PolyGraph repairedGraph, PolyGraph splitGraph, PolyGraph plainGraph)
        {
            var graphs = new List<PolyGraph> { resultGraph };
            if (repairedGraph != null && repairedGraph != resultGraph && repairedGraph != splitGraph) graphs.Add(repairedGraph);
            if (plainGraph != resultGraph) graphs.Add(plainGraph);
            return graphs;
        }

        /// <summary> TryPlanarize of each graph in turn until no face is dropped (each improvement is the result the next is compared with) </summary>
        internal static DPolyMesh TryPlanarize(IList<PolyGraph> graphs, int maxSides, DPolyMesh current, ref int dropped)
        {
            foreach (PolyGraph graph in graphs) {
                if (dropped == 0) break;
                current = TryPlanarize(graph, maxSides, current, ref dropped);
            }
            return current;
        }

        /// <summary>
        /// The faces of a copy of the graph without its crossing edges (RemoveCrossings), kept only if fewer faces are dropped than in the
        /// result so far (current, with dropped faces); else current.
        /// </summary>
        internal static DPolyMesh TryPlanarize(PolyGraph graph, int maxSides, DPolyMesh current, ref int dropped)
        {
            PolyGraph used;
            return TryPlanarize(graph, maxSides, current, ref dropped, out used);
        }

        /// <summary> as above; used is the graph the returned faces were built from: the planarized copy if it was kept, else graph </summary>
        internal static DPolyMesh TryPlanarize(PolyGraph graph, int maxSides, DPolyMesh current, ref int dropped, out PolyGraph used)
        {
            used = graph;
            PolyGraph c = CopyGraph(graph);
            if (RemoveCrossings(c) == 0) return current;
            int d;
            DPolyMesh r = BuildFaces(c, maxSides, out d);
            if (d >= dropped) return current;
            dropped = d;
            used = c;
            return r;
        }

        /// <summary>
        /// Unlinks the longer edge of every pair of graph edges that cross each other (no common vertex, the segments cross properly in the plane of
        /// the mean normal of their ends, and are no farther apart than a fifth of the shorter one): the lattice extraction can link two
        /// vertices over a valence-3 vertex of another patch that lies on or next to the link, whose own third link then crosses it. The
        /// faces are traced from the order of the neighbours around each vertex, which such a crossing breaks (a loop that visits vertices twice
        /// is dropped and the surface opens). The edges of a pair are compared by length, then by their vertex numbers, and all are
        /// removed at the end, so the result does not depend on the order of the search. An edge between two crease or boundary vertices (Kind above 0)
        /// is a link of a chain: if that is the longer one, the other goes instead, and if both are, neither (the chain stays connected).
        /// Returns the number of edges removed.
        /// </summary>
        internal static int RemoveCrossings(PolyGraph g)
        {
            int nv = g.Pos.Count;
            var ea = new List<int>(); var eb = new List<int>();
            double sumLen = 0;
            for (int i = 0; i < nv; ++i) foreach (int j in g.Adj[i]) if (i < j) { ea.Add(i); eb.Add(j); sumLen += (g.Pos[i] - g.Pos[j]).Length; }
            int ne = ea.Count;
            if (ne < 2 || !(sumLen > 0)) return 0;
            double cell = 2 * sumLen / ne;
            var cells = new Dictionary<long, List<int>>(EdgeKeyComparer.Instance);
            for (int e = 0; e < ne; ++e) {
                Vector3d p = g.Pos[ea[e]], q = g.Pos[eb[e]];
                double pad = CrossingDistance * (p - q).Length;       // the other edge's crossing point can be that far from this one (EdgesCross), in any direction
                long x0 = (long)Math.Floor((Math.Min(p.x, q.x) - pad) / cell), x1 = (long)Math.Floor((Math.Max(p.x, q.x) + pad) / cell);
                long y0 = (long)Math.Floor((Math.Min(p.y, q.y) - pad) / cell), y1 = (long)Math.Floor((Math.Max(p.y, q.y) + pad) / cell);
                long z0 = (long)Math.Floor((Math.Min(p.z, q.z) - pad) / cell), z1 = (long)Math.Floor((Math.Max(p.z, q.z) + pad) / cell);
                if ((x1 - x0 + 1) * (y1 - y0 + 1) * (z1 - z0 + 1) > 4096) continue;       // an edge that long is no lattice edge
                for (long x = x0; x <= x1; ++x) for (long y = y0; y <= y1; ++y) for (long z = z0; z <= z1; ++z) {
                    long key = (x & 0x1FFFFF) | ((y & 0x1FFFFF) << 21) | ((z & 0x1FFFFF) << 42);
                    List<int> l; if (!cells.TryGetValue(key, out l)) { l = new List<int>(); cells[key] = l; }
                    l.Add(e);
                }
            }
            var remove = new HashSet<int>();
            var tested = new HashSet<long>(EdgeKeyComparer.Instance);
            foreach (var kv in cells) {
                List<int> l = kv.Value;
                for (int i = 0; i < l.Count; ++i)
                    for (int j = i + 1; j < l.Count; ++j) {
                        int e = Math.Min(l[i], l[j]), f = Math.Max(l[i], l[j]);
                        if (!tested.Add((long)e * ne + f)) continue;
                        int a = ea[e], b = eb[e], c = ea[f], d = eb[f];
                        if (a == c || a == d || b == c || b == d) continue;
                        if (EdgesCross(g, a, b, c, d)) {
                            int drop = LongerEdge(g, ea, eb, e, f), keep = drop == e ? f : e;
                            // a link between two boundary / crease vertices is part of a chain: the other edge goes (neither if both are links)
                            if (IsChainLink(g, ea[drop], eb[drop])) { if (IsChainLink(g, ea[keep], eb[keep])) continue; drop = keep; }
                            remove.Add(drop);
                        }
                    }
            }
            foreach (int e in remove.OrderBy(x => x)) g.Unlink(ea[e], eb[e]);
            return remove.Count;
        }

        static bool IsChainLink(PolyGraph g, int a, int b) { return g.Kind[a] >= 1 && g.Kind[b] >= 1; }

        static int LongerEdge(PolyGraph g, List<int> ea, List<int> eb, int e, int f)
        {
            double le = (g.Pos[ea[e]] - g.Pos[eb[e]]).LengthSquared, lf = (g.Pos[ea[f]] - g.Pos[eb[f]]).LengthSquared;
            return le > lf ? e : lf > le ? f : Math.Min(e, f);
        }

        /// <summary> two edges cross only if their crossing points are no farther apart than this part of the shorter edge </summary>
        const double CrossingDistance = 0.2;

        static bool EdgesCross(PolyGraph g, int a, int b, int c, int d)
        {
            Vector3d n = g.Nrm[a] + g.Nrm[b] + g.Nrm[c] + g.Nrm[d];
            double nl = n.Length;
            if (!(nl > 1.0)) return false;           // the normals of the ends do not agree (a sharp edge or two sheets): no plane to project on
            n /= nl;
            Vector3d pa = g.Pos[a], pb = g.Pos[b], pc = g.Pos[c], pd = g.Pos[d];
            Vector3d ab = pb - pa, cd = pd - pc;
            double o1 = n.Dot(ab.Cross(pc - pa)), o2 = n.Dot(ab.Cross(pd - pa)), o3 = n.Dot(cd.Cross(pa - pc)), o4 = n.Dot(cd.Cross(pb - pc));
            if (!((o1 > 0 && o2 < 0 || o1 < 0 && o2 > 0) && (o3 > 0 && o4 < 0 || o3 < 0 && o4 > 0))) return false;      // (signs, not products: no underflow)
            // the point of the crossing on each, along the segment: their distance in the direction of the normal
            double u = o1 / (o1 - o2);        // on (c, d)
            Vector3d x = pa + (o3 / (o3 - o4)) * ab, y = pc + u * cd;
            double near = CrossingDistance * Math.Min(ab.Length, cd.Length);
            return (x - y).Length <= near;
        }

        internal static PolyGraph CopyGraph(PolyGraph g)
        {
            var c = new PolyGraph();
            for (int i = 0; i < g.Pos.Count; ++i) { c.Add(g.Pos[i], g.Nrm[i], g.Kind[i]); c.Spc[i] = g.Spc[i]; }
            for (int i = 0; i < g.Pos.Count; ++i) foreach (int j in g.Adj[i]) if (i < j) c.Link(i, j);
            return c;
        }

        /// <summary>
        /// The creases of the input (MeshTopology with CreaseAngleDegrees) as chains of segments: each chain runs between two vertices where
        /// the crease ends or meets others (degree other than 2), or is a closed loop, with the arc length along it. Used to correct the
        /// lattice graph of PositionField at creases, which the extraction draws only approximately: a crease vertex lies on a straight
        /// lattice line (up to 0.12 s off a curved or facetted crease), a corner cluster is the mean of merged lattice points (up to 0.14 s off
        /// its corner), two lattice points of a stretched crease can be joined over a vertex between them (a chord) while two consecutive ones are
        /// not joined, and a quad edge along a curved crease can be so long that its middle is more than 0.1 s from the curve.
        /// </summary>
        internal sealed class CreaseIndex
        {
            readonly List<Vector3d> A = new List<Vector3d>(), B = new List<Vector3d>();
            readonly List<int> chainOf = new List<int>();
            readonly List<double> arc0 = new List<double>();          // arc length at A along the chain
            readonly List<double> chainLength = new List<double>();
            readonly List<bool> chainClosed = new List<bool>();
            readonly List<Vector3d> corners = new List<Vector3d>();
            readonly Dictionary<long, List<int>> cells = new Dictionary<long, List<int>>(EdgeKeyComparer.Instance);
            readonly double s, cell;

            public int Count { get { return A.Count; } }

            public CreaseIndex(DMesh3 mesh, double creaseAngleDegrees, double cornerAngleDegrees, double edgeLength)
            {
                s = edgeLength; cell = Math.Max(2 * edgeLength, double.Epsilon);
                var topo = new MeshTopology(mesh) { CreaseAngle = creaseAngleDegrees, CorrectlyRoundedThreshold = true };
                topo.Compute();
                var nb = new SortedDictionary<int, List<int>>();       // vertex -> crease edges
                foreach (int eid in topo.CreaseEdges.OrderBy(e => e)) {
                    Index2i ev = mesh.GetEdgeV(eid);
                    if (!nb.ContainsKey(ev.a)) nb[ev.a] = new List<int>();
                    if (!nb.ContainsKey(ev.b)) nb[ev.b] = new List<int>();
                    nb[ev.a].Add(eid); nb[ev.b].Add(eid);
                }
                double cosCorner = CoreMath.Cos(cornerAngleDegrees * Math.PI / 180);
                foreach (var kv in nb) {
                    bool corner = kv.Value.Count != 2;
                    if (!corner) {
                        Index2i e0 = mesh.GetEdgeV(kv.Value[0]), e1 = mesh.GetEdgeV(kv.Value[1]);
                        Vector3d p = mesh.GetVertex(kv.Key);
                        Vector3d d0 = p - mesh.GetVertex(e0.a == kv.Key ? e0.b : e0.a), d1 = mesh.GetVertex(e1.a == kv.Key ? e1.b : e1.a) - p;
                        double l0 = d0.Length, l1 = d1.Length;
                        corner = !(l0 > 0 && l1 > 0) || d0.Dot(d1) / (l0 * l1) < cosCorner;
                    }
                    if (corner) corners.Add(mesh.GetVertex(kv.Key));
                }
                var used = new HashSet<int>();
                // open chains from the vertices of degree != 2, then the loops
                foreach (var kv in nb) {
                    if (kv.Value.Count == 2) continue;
                    foreach (int e in kv.Value) if (!used.Contains(e)) Walk(mesh, nb, used, kv.Key, e, false);
                }
                foreach (var kv in nb) {
                    foreach (int e in kv.Value) if (!used.Contains(e)) Walk(mesh, nb, used, kv.Key, e, true);
                }
                for (int i = 0; i < A.Count; ++i) InsertSegment(i);
            }

            // the cells the segment passes through (a grid traversal), so a long segment costs its length and not the volume of its box
            void InsertSegment(int i)
            {
                Vector3d a = A[i], d = B[i] - A[i];
                var c = new long[3]; var e = new long[3]; var step = new int[3]; var tMax = new double[3]; var tDelta = new double[3];
                long total = 1;
                for (int k = 0; k < 3; ++k) {
                    c[k] = (long)Math.Floor(a[k] / cell); e[k] = (long)Math.Floor(B[i][k] / cell);
                    total += Math.Abs(e[k] - c[k]);
                    if (d[k] > 0) { step[k] = 1; tMax[k] = ((c[k] + 1) * cell - a[k]) / d[k]; tDelta[k] = cell / d[k]; }
                    else if (d[k] < 0) { step[k] = -1; tMax[k] = (c[k] * cell - a[k]) / d[k]; tDelta[k] = -cell / d[k]; }
                    else { tMax[k] = tDelta[k] = double.PositiveInfinity; }
                }
                for (long n = 0; n < total; ++n) {
                    List<int> l; long key = Key(c[0], c[1], c[2]);
                    if (!cells.TryGetValue(key, out l)) { l = new List<int>(); cells[key] = l; }
                    l.Add(i);
                    int m = tMax[0] <= tMax[1] ? (tMax[0] <= tMax[2] ? 0 : 2) : (tMax[1] <= tMax[2] ? 1 : 2);
                    if (c[m] == e[m]) { m = -1; for (int k = 0; k < 3; ++k) if (c[k] != e[k] && (m < 0 || tMax[k] < tMax[m])) m = k; if (m < 0) break; }
                    c[m] += step[m]; tMax[m] += tDelta[m];
                }
            }

            void Walk(DMesh3 mesh, SortedDictionary<int, List<int>> nb, HashSet<int> used, int v0, int e0, bool closed)
            {
                int chain = chainLength.Count; double arc = 0; int v = v0, e = e0;
                while (true) {
                    used.Add(e);
                    Index2i ev = mesh.GetEdgeV(e);
                    int w = ev.a == v ? ev.b : ev.a;
                    Vector3d pa = mesh.GetVertex(v), pb = mesh.GetVertex(w);
                    A.Add(pa); B.Add(pb); chainOf.Add(chain); arc0.Add(arc);
                    arc += (pb - pa).Length;
                    v = w;
                    List<int> es = nb[v];
                    if (es.Count != 2) break;
                    int next = es[0] == e ? es[1] : es[0];
                    if (used.Contains(next)) break;
                    e = next;
                }
                chainLength.Add(arc); chainClosed.Add(closed || (v == v0));
            }

            static long Key(long x, long y, long z) { return (x & 0x1FFFFF) | ((y & 0x1FFFFF) << 21) | ((z & 0x1FFFFF) << 42); }
            Tuple<long, long, long> Cell(Vector3d p) { return Tuple.Create((long)Math.Floor(p.x / cell), (long)Math.Floor(p.y / cell), (long)Math.Floor(p.z / cell)); }

            /// <summary> the crease point nearest to p within maxDist: its segment, the parameter on it and the distance (false if none) </summary>
            public bool Nearest(Vector3d p, double maxDist, out int seg, out double t, out double dist)
            {
                seg = -1; t = 0; dist = double.MaxValue;
                var lo = Cell(new Vector3d(p.x - maxDist, p.y - maxDist, p.z - maxDist)); var hi = Cell(new Vector3d(p.x + maxDist, p.y + maxDist, p.z + maxDist));
                for (long x = lo.Item1; x <= hi.Item1; ++x) for (long y = lo.Item2; y <= hi.Item2; ++y) for (long z = lo.Item3; z <= hi.Item3; ++z) {
                    List<int> l;
                    if (!cells.TryGetValue(Key(x, y, z), out l)) continue;
                    foreach (int i in l) {
                        Vector3d ab = B[i] - A[i]; double l2 = ab.LengthSquared;
                        double tt = l2 > 0 ? Math.Max(0, Math.Min(1, (p - A[i]).Dot(ab) / l2)) : 0;
                        double d = (p - (A[i] + tt * ab)).Length;
                        if (d < dist || (d == dist && i < seg)) { dist = d; seg = i; t = tt; }
                    }
                }
                return seg >= 0 && dist <= maxDist;
            }

            Vector3d PointAt(int seg, double t) { return A[seg] + t * (B[seg] - A[seg]); }
            double ArcAt(int seg, double t) { return arc0[seg] + t * (B[seg] - A[seg]).Length; }

            /// <summary>
            /// Moves the crease vertices (kind 1) within 0.25 edge lengths of a crease onto it (the nearest point), and the corner vertices
            /// (kind 2) within 0.35 edge lengths of a corner of the creases onto it
            /// </summary>
            public int Snap(PolyGraph g)
            {
                int moved = 0;
                for (int v = 0; v < g.Pos.Count; ++v) {
                    if (g.Kind[v] < 1) continue;
                    Vector3d p = g.Pos[v];
                    if (g.Kind[v] == 2) {
                        Vector3d best = p; double bd = double.MaxValue;
                        foreach (Vector3d c in corners) { double d = (p - c).Length; if (d < bd) { bd = d; best = c; } }
                        if (bd > 0 && bd <= 0.35 * s) { g.Pos[v] = best; moved++; }
                        continue;
                    }
                    int seg; double t, dist;
                    if (Nearest(p, 0.25 * s, out seg, out t, out dist) && dist > 0) { g.Pos[v] = PointAt(seg, t); moved++; }
                }
                return moved;
            }

            // the graph vertices of kind 1 and 2 on each chain (within 0.05 s of it), by arc length
            List<List<KeyValuePair<double, int>>> VerticesByChain(PolyGraph g)
            {
                var lists = new List<List<KeyValuePair<double, int>>>();
                for (int c = 0; c < chainLength.Count; ++c) lists.Add(new List<KeyValuePair<double, int>>());
                for (int v = 0; v < g.Pos.Count; ++v) {
                    if (g.Kind[v] < 1) continue;
                    int seg; double t, dist;
                    if (!Nearest(g.Pos[v], 0.05 * s, out seg, out t, out dist)) continue;
                    lists[chainOf[seg]].Add(new KeyValuePair<double, int>(ArcAt(seg, t), v));
                }
                foreach (var l in lists) l.Sort((x, y) => { int c = x.Key.CompareTo(y.Key); return c != 0 ? c : x.Value.CompareTo(y.Value); });
                return lists;
            }

            /// <summary>
            /// The vertices on a crease in order of the arc length: consecutive ones are joined (if the crease between them is at most 2.5 edge
            /// lengths long), two that are joined with another vertex between them (a chord) are not. A closed chain wraps around.
            /// </summary>
            public int RepairLinks(PolyGraph g)
            {
                int changes = 0;
                var lists = VerticesByChain(g);
                for (int c = 0; c < lists.Count; ++c) {
                    var l = lists[c]; int n = l.Count;
                    if (n < 2) continue;
                    bool closed = chainClosed[c];
                    // chords first: a link between vertices that are not neighbours in the order (the shorter way round for a loop)
                    var pos = new Dictionary<int, int>();
                    for (int i = 0; i < n; ++i) pos[l[i].Value] = i;
                    for (int i = 0; i < n; ++i) {
                        int u = l[i].Value;
                        foreach (int w in g.Adj[u].ToArray()) {
                            int j;
                            if (!pos.TryGetValue(w, out j) || j <= i) continue;
                            int gap = j - i; if (closed) gap = Math.Min(gap, n - gap);
                            if (gap > 1 && l[j].Key - l[i].Key > 1e-9 * s && (g.Pos[u] - g.Pos[w]).Length > 0) { g.Unlink(u, w); changes++; }
                        }
                    }
                    int pairs = closed ? n : n - 1;
                    for (int i = 0; i < pairs; ++i) {
                        int u = l[i].Value, w = l[(i + 1) % n].Value;
                        if (u == w || g.Has(u, w)) continue;
                        double gapLen = (i + 1 < n) ? l[i + 1].Key - l[i].Key : chainLength[c] - l[i].Key + l[0].Key;
                        if (gapLen > 1e-9 * s && gapLen <= 2.5 * s) { g.Link(u, w); changes++; }
                    }
                }
                return changes;
            }

            // an edge between two crease vertices is split at the crease if its middle is farther than this from it (in edge lengths)
            const double SplitTolerance = 0.08;

            /// <summary>
            /// An edge between two consecutive vertices of a crease whose middle is farther than 0.08 edge lengths from the crease is split at the
            /// point of the crease nearest to its middle (the farthest first, at most budget splits, at most 6 rounds): the quads of a curved crease (a rim) are straight
            /// chords, and the lattice spacing along it varies by up to a factor 2, so a chord of 1.7 s on a circle of 4 s radius is 0.12 s off.
            /// The two faces at the edge get a corner (a quad becomes a pentagon). True if a vertex was added.
            /// </summary>
            public bool SplitLongEdges(PolyGraph g, int budget)
            {
                bool any = false;
                for (int round = 0; round < 6 && budget > 0; ++round) {
                    // the candidates of this round, the farthest from the crease first (ties by the vertex ids), as many as the budget allows
                    var cand = new List<(double d, int a, int b, int seg, double t)>();
                    var lists = VerticesByChain(g);
                    for (int ci = 0; ci < lists.Count; ++ci) {
                        var l = lists[ci];
                        int n = l.Count, pairs = chainClosed[ci] ? n : n - 1;
                        for (int i = 0; i < pairs && n > 1; ++i) {
                            int a = l[i].Value, b = l[(i + 1) % n].Value;
                            if (a == b || !g.Has(a, b)) continue;
                            double gap = i + 1 < n ? l[i + 1].Key - l[i].Key : chainLength[ci] - l[i].Key + l[0].Key;
                            // the point of the chord farthest from the crease, of the quarter points and the middle (the chord is off most near the middle)
                            int seg = -1; double t = 0, d = 0;
                            foreach (double f in new[] { 0.25, 0.5, 0.75 }) {
                                int sg; double tt, dd;
                                if (Nearest(g.Pos[a] + f * (g.Pos[b] - g.Pos[a]), 0.5 * s, out sg, out tt, out dd) && dd > d) { d = dd; seg = sg; t = tt; }
                            }
                            if (seg < 0 || d <= SplitTolerance * s) continue;
                            double rel = ArcAt(seg, t) - l[i].Key;
                            if (rel < 0 && chainClosed[ci]) rel += chainLength[ci];
                            if (!(rel > 0.2 * gap && rel < 0.8 * gap)) continue;
                            cand.Add((d, a, b, seg, t));
                        }
                    }
                    if (cand.Count == 0) break;
                    cand.Sort((x, y) => { int c = y.d.CompareTo(x.d); if (c != 0) return c; c = x.a.CompareTo(y.a); return c != 0 ? c : x.b.CompareTo(y.b); });
                    foreach (var c in cand) {
                        if (budget <= 0) break;
                        if (!g.Has(c.a, c.b)) continue;
                        Vector3d nn = g.Nrm[c.a] + g.Nrm[c.b]; double nl = nn.Length;
                        int p = g.Add(PointAt(c.seg, c.t), nl > 0 ? nn / nl : g.Nrm[c.a], 1);
                        g.Spc[p] = 0.5 * (g.Spc[c.a] + g.Spc[c.b]);
                        g.Unlink(c.a, c.b); g.Link(c.a, p); g.Link(p, c.b);
                        any = true; budget--;
                    }
                }
                return any;
            }
        }

        /// <summary> removes the vertices of valence 1 and the chains they leave; true if there was one </summary>
        internal static bool PruneDangling(PolyGraph g)
        {
            bool any = false;
            var stack = new Stack<int>();
            for (int k = 0; k < g.Adj.Count; ++k) if (g.Adj[k].Count == 1) stack.Push(k);
            while (stack.Count > 0) {
                int k = stack.Pop();
                if (g.Adj[k].Count != 1) continue;
                int o = g.Adj[k][0];
                any = true;
                g.Unlink(k, o);
                if (g.Adj[o].Count == 1) stack.Push(o);
            }
            return any;
        }

        /// <summary>
        /// edges shorter than this (in units of the edge length, of the local spacing with SizeAdaptation) are collapsed by the cleanup: their end points are one point. Default 0.6 (owner
        /// 2026-11-19; it was 0.4): collapses short boundary edges (open patch 32 -> 17 irregular vertices before #1179, 9 / 99.2 % quads after #1179),
        /// and closed shapes change by at most 2 irregular vertices (QUAD_REMESHING.md 4.2)
        /// </summary>
        public double CollapseLength = 0.6;
        /// <summary> short edges collapsed and valence 2 vertices removed by the last Compute() </summary>
        public int CollapsedEdges, RemovedValence2;
        /// <summary> faces of the traced graph that are not in the result (the outer loops of an open mesh, folded faces, faces above MaxFaceSides) </summary>
        public int DroppedFaces;

        // The paper's cleanup: collapse of near-coincident points (edges shorter than CollapseLength s, shortest first; a corner
        // of the boundary keeps its position), removal of valence 2 vertices that are not on the boundary (the two edges become
        // one), and the dangling edges that these leave; repeated while something changes.
        internal static void CleanupGraph(PolyGraph g, double s, double collapseLength, out int collapsedEdges, out int removedValence2, bool preserveCreases = false)
        {
            collapsedEdges = 0; removedValence2 = 0;
            double lim0 = collapseLength * s;       // the limit is relative to the local spacing (a factor 1 without a size field)
            for (int round = 0; round < 8; ++round) {
                bool changed = false;
                var cand = new List<(double, int, int)>();
                for (int a = 0; a < g.Pos.Count; ++a)
                    foreach (int b in g.Adj[a])
                        if (a < b) { double l = (g.Pos[a] - g.Pos[b]).Length; if (l < lim0 * Math.Min(g.Spc[a], g.Spc[b])) cand.Add((l, a, b)); }
                cand.Sort();
                foreach (var c in cand) {
                    int a = c.Item2, b = c.Item3;
                    if (!g.Has(a, b) || (g.Pos[a] - g.Pos[b]).Length >= lim0 * Math.Min(g.Spc[a], g.Spc[b])) continue;
                    if (g.Kind[a] == 2 && g.Kind[b] == 2) continue;
                    if (g.Kind[b] > g.Kind[a]) { int t = a; a = b; b = t; }
                    // the vertex of the higher kind keeps its place (a boundary/crease vertex stays on its lattice line, a corner on its point)
                    Vector3d p = g.Kind[a] > g.Kind[b] ? g.Pos[a] : 0.5 * (g.Pos[a] + g.Pos[b]);
                    g.Pos[a] = p;
                    g.Spc[a] = 0.5 * (g.Spc[a] + g.Spc[b]);
                    if (!(preserveCreases && g.Kind[a] > g.Kind[b])) {
                        Vector3d nn = g.Nrm[a] + g.Nrm[b]; double nl = nn.Length; if (nl > 0) g.Nrm[a] = nn / nl;
                    }
                    foreach (int x in g.Adj[b].ToArray()) { g.Unlink(b, x); if (x != a) g.Link(a, x); }
                    collapsedEdges++; changed = true;
                }
                for (int v = 0; v < g.Pos.Count; ++v)
                    if (g.Adj[v].Count == 2 && g.Kind[v] == 0) {
                        int a = g.Adj[v][0], b = g.Adj[v][1];
                        g.Unlink(v, a); g.Unlink(v, b); g.Link(a, b);
                        removedValence2++; changed = true;
                    }
                if (PruneDangling(g)) changed = true;
                if (!changed) break;
            }
        }

        // ------------------------------------------------------------------------------------------------ faces

        /// <summary>
        /// the faces of the polygon graph: for every vertex the neighbours sorted counter-clockwise in the tangent plane (normal Nrm),
        /// every directed edge is traced to the face on its left; the faces are turned as a whole to agree with the normals (a majority vote); faces that
        /// face away from the normals (the outer loops of an open graph, folded faces) and faces with more than maxSides sides are
        /// dropped (counted in dropped). Dangling edges are pruned first. Vertices without a face are not in the result.
        /// </summary>
        internal static DPolyMesh BuildFaces(PolyGraph g, int maxSides, out int dropped, Dictionary<int, int[]> rotations = null, Func<int[], bool> rescue = null)
        {
            PruneDangling(g);
            int nv = g.Pos.Count;
            // neighbours around each vertex, counter-clockwise about the normal, from the first neighbour
            var order = new int[nv][];
            for (int k = 0; k < nv; ++k) {
                List<int> nb = g.Adj[k];
                if (nb.Count == 0) { order[k] = new int[0]; continue; }
                Vector3d nk = g.Nrm[k];
                Vector3d d0 = g.Pos[nb[0]] - g.Pos[k]; Vector3d e = d0 - d0.Dot(nk) * nk;
                double el = e.Length; if (el > 0) e /= el;
                Vector3d b = nk.Cross(e);
                var keys = new double[nb.Count]; var ids = nb.ToArray();
                for (int u = 0; u < ids.Length; ++u) { Vector3d d = g.Pos[ids[u]] - g.Pos[k]; keys[u] = CoreMath.Atan2(d.Dot(b), d.Dot(e)); }
                Array.Sort(keys, ids);
                order[k] = ids;
            }
            if (rotations != null) foreach (var kv in rotations) if (kv.Key < nv && kv.Value.Length == order[kv.Key].Length) order[kv.Key] = kv.Value;
            var used = new bool[nv][];
            for (int k = 0; k < nv; ++k) used[k] = new bool[order[k].Length];
            var faces = new List<int[]>();
            for (int u = 0; u < nv; ++u)
                for (int s0 = 0; s0 < order[u].Length; ++s0) {
                    if (used[u][s0]) continue;
                    var face = new List<int>();
                    int a = u, sa = s0; bool closed = true;
                    while (!used[a][sa]) {
                        used[a][sa] = true; face.Add(a);
                        int b = order[a][sa];
                        int r = Array.IndexOf(order[b], a);
                        int sb = (r - 1 + order[b].Length) % order[b].Length;
                        a = b; sa = sb;
                        if (face.Count > 4 * maxSides + 64) { closed = false; break; }
                    }
                    if (closed && a == u && sa == s0) faces.Add(face.ToArray());
                }
            // orientation: face loops are traced with one winding; make it agree with the normals
            double agree = 0;
            var area = new double[faces.Count];
            for (int f = 0; f < faces.Count; ++f) {
                Vector3d nw = Vector3d.Zero, nsum = Vector3d.Zero; int[] fv = faces[f];
                Vector3d p0 = g.Pos[fv[0]];
                for (int k = 1; k + 1 < fv.Length; ++k) nw += (g.Pos[fv[k]] - p0).Cross(g.Pos[fv[k + 1]] - p0);
                foreach (int v in fv) nsum += g.Nrm[v];
                area[f] = nw.Dot(nsum);
                agree += Math.Sign(area[f]);
            }
            bool flip = agree < 0;
            var mesh = new DPolyMesh();
            dropped = 0;
            // the faces that stay, their loops turned to agree with the normals
            var kept = new List<int>(); var loops = new int[faces.Count][];
            for (int f = 0; f < faces.Count; ++f) {
                int[] fv = faces[f];
                double a = flip ? -area[f] : area[f];
                if (fv.Length < 3 || fv.Length > maxSides) { dropped++; continue; }
                if (flip) { fv = (int[])fv.Clone(); Array.Reverse(fv); }
                // the outer loop of an open mesh, a folded face, a hole: dropped, unless rescue (the surface repair) takes it for a face (a sliver across a fold)
                if (!(a > 0) && !(rescue != null && rescue(fv))) { dropped++; continue; }
                loops[f] = fv; kept.Add(f);
            }
            // A vertex whose kept faces form more than one fan (the faces touch only at the vertex: a degenerate star of the extraction, a hole or the outer
            // loop between them) is split into one copy per fan, numbered by the smallest face index of the fan: the polygon mesh is then manifold
            // at every vertex. A mesh without such a vertex is built exactly as before.
            var inc = new List<int>[nv];
            foreach (int f in kept) foreach (int v in loops[f]) { if (inc[v] == null) inc[v] = new List<int>(); inc[v].Add(f); }
            Dictionary<long, int> fanOf = null;      // (face, vertex) -> fan number above 0
            for (int v = 0; v < nv; ++v) {
                List<int> fs = inc[v];
                if (fs == null || fs.Count < 2) continue;
                var parent = new int[fs.Count];
                for (int i = 0; i < parent.Length; ++i) parent[i] = i;
                var byNb = new Dictionary<int, int>();
                for (int i = 0; i < fs.Count; ++i) {
                    int[] lv = loops[fs[i]]; int c = Array.IndexOf(lv, v);
                    foreach (int w in new[] { lv[(c + 1) % lv.Length], lv[(c + lv.Length - 1) % lv.Length] }) {
                        int o;
                        if (byNb.TryGetValue(w, out o)) { int ra = Find(parent, i), rb = Find(parent, o); if (ra != rb) parent[Math.Max(ra, rb)] = Math.Min(ra, rb); }
                        else byNb[w] = i;
                    }
                }
                int fans = 0;
                for (int i = 0; i < fs.Count; ++i) if (Find(parent, i) == i) fans++;
                if (fans < 2) continue;
                var number = new Dictionary<int, int>();     // root -> fan number, in the order of the faces
                for (int i = 0; i < fs.Count; ++i) {
                    int r = Find(parent, i), n;
                    if (!number.TryGetValue(r, out n)) { n = number.Count; number[r] = n; }
                    if (n > 0) { if (fanOf == null) fanOf = new Dictionary<long, int>(EdgeKeyComparer.Instance); fanOf[(long)fs[i] * nv + v] = n; }
                }
            }
            int[] remap = new int[nv];
            for (int k = 0; k < nv; ++k) remap[k] = -1;
            var copies = fanOf == null ? null : new Dictionary<long, int>(EdgeKeyComparer.Instance);      // (vertex, fan) -> mesh vertex
            var buf = new List<int>();
            foreach (int f in kept) {
                int[] fv = loops[f];
                buf.Clear();
                for (int k = 0; k < fv.Length; ++k) {
                    int v = fv[k], fan;
                    if (fanOf != null && fanOf.TryGetValue((long)f * nv + v, out fan)) {
                        long key = (long)v * (nv + 1) + fan; int id;
                        if (!copies.TryGetValue(key, out id)) { id = mesh.AppendVertex(g.Pos[v].x, g.Pos[v].y, g.Pos[v].z); copies[key] = id; }
                        buf.Add(id);
                    } else {
                        if (remap[v] < 0) { remap[v] = mesh.AppendVertex(g.Pos[v].x, g.Pos[v].y, g.Pos[v].z); }
                        buf.Add(remap[v]);
                    }
                }
                mesh.AppendFace(buf, 0);
            }
            return mesh;
        }
    }
}
