// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.CompilerServices;
using System.Threading;
using g3;
using g3.CoreMathPort;

// MeshTetrahedralization: this file holds the options, results and one computation. Further parts (.Tolerance, .KeepSurface and the other parts start with what they hold):
//   MeshTetrahedralization.Sizing.cs: size fields, the wrap's alpha and the estimate of the tet count
//   MeshTetrahedralization.Tries.cs: the tries of one computation and their judgement
//   MeshTetrahedralization.Refiner.cs: the Delaunay refiner
namespace gs
{
    /// <summary>
    /// Tetrahedral mesh of any input. A closed one without size or wrap options is meshed without a wrap (Method, MeshEnvelopeTetrahedralization); all others, and one where that refuses, as follows.
    /// With the wrap (docs/algorithms/TET_MESHING.md, stage 1): the alpha wrap (MeshAlphaWrap), whose inside
    /// cells are already a valid tet mesh of the wrap surface, refined inside by Delaunay refinement (Shewchuk, "Tetrahedral mesh
    /// generation by Delaunay refinement", SoCG 1998; Cheng, Dey, Shewchuk, "Delaunay Mesh Generation", 2012): a bad inside tet
    /// (radius-edge ratio above MaxRadiusEdgeRatio, or circumradius above MaxCircumradius) gets its circumcentre.
    ///
    /// The surface is fixed during the refinement: a point is kept only if every cell its insertion removes is inside, otherwise the
    /// insertion is undone (Delaunay3.UndoLastInsert) and counted (refused_surface). Then no surface facet lies inside the cavity, so
    /// every surface facet stays a facet, and the new cells are inside; the test is on exact labels. With PeelBoundarySlivers = false
    /// the boundary is therefore the wrap surface exactly (same vertices, same triangles). With peeling (the default) it is the wrap
    /// surface after 2-2 flips of peeled boundary slivers: the same vertices (all the wrap's), still closed, 2-manifold and
    /// intersection-free, touching no input triangle (exact), moved inwards by at most the heights of the peeled slivers.
    /// Stage 2 (Improve, the default; TetMeshImprover) then flips and smooths; with BoundarySlideFactor > 0 it also moves boundary
    /// vertices, each by at most BoundarySlideFactor offsets from its wrap position (cumulative; with FinalDihedralDegrees as far again), every move checked exactly: all
    /// tets stay positive, the boundary stays free of self-intersections and the input strictly inside it (TET_MESHING.md).
    /// Every tet is exactly positively oriented (Delaunay3). The price: a bad tet whose circumcentre lies beyond the surface, or
    /// whose cavity would reach it, stays (counted in unrefined_bad_tets); the surface's own quality bounds those tets.
    ///
    /// Termination: no point is inserted closer than MinFeatureFactor * min(Offset, Alpha - Offset) to a vertex (the floor, in units
    /// of the wrap's own vertex separation), so the vertices are a packing of a bounded region and the number of insertions is
    /// finite whatever the input's angles; tets whose point the floor refuses are counted (refused_floor, unrefined_bad_tets).
    ///
    /// The refinement has a work bound (MaxTrialInsertionsPerWrapVertex): below a radius-edge bound of 2 termination is not proven, and near 1 it does
    /// not end in practice; the run then stops with status PointLimitReached and Targets says what was reached (TET_MESHING.md).
    ///
    /// Enclosed cavities: the wrap sees the outer surface only, so a hollow solid (a closed inward shell inside an outward one) would be
    /// filled; such an input is refused with TetStatus.CavityInput (Error names the components) unless FillEnclosedCavities is true. Meshing the
    /// cavity as a hole is a roadmap item (docs/internal/roadmap/alpha-wrap-and-repair.md).
    ///
    /// Success says that the tets are valid and, by default, that their volume is within 5 % of the input's, its through holes and parts are there and no place of the surfaces is more than 2 % of the
    /// diagonal apart: Fidelity gives the volume drift and the distances of a result, and MaxVolumeError, RequireSameTopology, RequireSameSolid, MaxWholeDistance and MaxRelativeDistance set the limits.
    ///
    /// Deterministic (bit-identical across MaxThreads); relative parameters only, so scaling the input by 2^k gives the scaled result bit for bit.
    /// </summary>
    public partial class MeshTetrahedralization
    {
        public DMesh3 Mesh;
        /// <summary> the wrap's parameters (MeshAlphaWrap.RelativeAlpha / RelativeOffset: the bounding box diagonal over alpha / offset).
        /// The default alpha is diagonal / 40, coarser than the wrap's own default of / 100 (docs/algorithms/TET_MESHING.md; 500-mesh
        /// Thingi10K sample: every tet >= 10 degrees on 494 instead of 461 meshes, the input-to-boundary distance 0.77x, 1.3x the time, 1.7x the
        /// tets). Larger values follow the input more closely at more tets. </summary>
        public double RelativeAlpha = 40, RelativeOffset = 600;
        /// <summary> the wrap does not enter a space through a gap of the input narrower than its ball (MeshAlphaWrap.GuardNarrowPassages; default true, false: the wraps of before) </summary>
        public bool WrapGuardNarrowPassages = true;
        /// <summary>
        /// Experimental (#4500, decided by 2027-01-25): measured on 39 real models only.
        /// Surface fidelity target, absolute, in the input's units (docs/algorithms/TET_MESHING.md); 0, a negative value, NaN or infinity = off
        /// (the default: the uniform alpha, the output as before bit for bit). With a value above 0 the wrap is refined only where the input is farther
        /// than this from the wrap's boundary: the wrap at RelativeAlpha measures the distance of area-weighted input samples to its boundary
        /// (concave detail and thin gaps are bridged there, and that is where the distance is), and the next wrap uses a local alpha
        /// (MeshAlphaWrap.AlphaField) of alpha * MaxSurfaceDeviation / distance, between alpha / 4 and alpha, graded with a slope of 0.25. One
        /// pass costs one more wrap, and the tets stay below those of a uniform alpha with the same deviation (on 39 Thingi10K meshes about 0.6x
        /// the tets of the uniform alpha / 80 for its maximum distance). The distance cannot go below about 2 offsets (the offset surface
        /// is the least distance of the wrap): the tolerance is raised to that, and the alpha floor of alpha / 4 bounds what is reachable;
        /// Counts["local_alpha_fine_samples"] says how many samples got a finer alpha. The wrap's surface angle refinement (SurfaceMinAngleDegrees) is not used
        /// with it (the short edges it adds where alpha changes cost the dihedral floor). Only for an input with triangles; without,
        /// the option does nothing. Combines with every other option; the local alpha is for the wrap's boundary, the tets inside follow it.
        /// </summary>
        public double MaxSurfaceDeviation = 0;
        /// <summary>
        /// Experimental (#4500, decided by 2027-01-25): measured on 39 real models only.
        /// the passes of the local alpha (MaxSurfaceDeviation), 1 to 3 (other values count as 1): every pass measures the distance of the wrap before it and refines
        /// its alpha where it is still above the tolerance, at one more wrap. Two passes reach about 0.87x the maximum distance of one at 1.1x the tets
        /// </summary>
        public int LocalAlphaPasses = 1;
        /// <summary>
        /// Experimental (#4500, decided by 2027-01-25): measured on 24 real models only (19 recovered), before the corner step was added.
        /// Sharp creases in the boundary (docs/algorithms/TET_MESHING.md, P4(b), S1-F); 0, a negative value, NaN or infinity = off (the default: the
        /// boundary is the alpha wrap's rounded surface, S1-R, the output as before bit for bit). With a value above 0 (30 is suggested) the wrap's
        /// surface gets the sharp-feature pass (vertices onto the offset surface's planes and creases, edges split and flipped along input edges whose
        /// faces turn by more than this many degrees), is made Delaunay conforming (surface edge flips, then Steiner points on missing edges and
        /// triangles) and is meshed as the boundary. Concave creases, which the wrap bridges at the scale of alpha, come out 3 to 6 times closer on CAD-like solids (much less on scanned meshes); convex
        /// creases are within one offset either way. If the recovery does not finish (budget, floor, acute creases) the rounded wrap is meshed instead and
        /// Counts["crease_recovery_failed"] = 1 (Status is not changed). Counts: crease_recovered, crease_flips, crease_steiner, crease_missing_triangles /
        /// _edges (before the recovery). An input without creases above the angle gives the S1-R output. Targets says whether a crease below about 20 degrees
        /// kept every tet above the minimum dihedral angle (it cannot: tets at a crease are bounded by its angle).
        /// With the option the run uses a copy of Mesh in a canonical numbering (vertices by coordinates, triangles by ids), so the result depends only on the
        /// geometry of Mesh, not on its vertex and triangle ids (the wrap and the recovery are chaotic in that order); Mesh itself is not changed.
        /// </summary>
        public double CreaseAngleDegrees = 0;
        /// <summary> (tests) the Steiner points the crease recovery may insert; negative = the default budget </summary>
        internal int CreaseSteinerLimit = -1;
        /// <summary>
        /// radius-edge bound rho (> 2 for the termination argument without the floor). Not checked: NaN, 0 or a negative value
        /// marks every tet bad, so the refinement runs until the work bound (PointLimitReached; with a size bound until MaxSteinerPoints)
        /// </summary>
        public double MaxRadiusEdgeRatio = 2;
        /// <summary> size bound: tets whose circumradius is larger than this are refined; 0, a negative value, NaN or +infinity = none (the mesh is graded by the surface) </summary>
        public double MaxCircumradius = 0;
        /// <summary>
        /// size control, interior only (docs/algorithms/TET_MESHING.md): a uniform target edge length h (absolute, in the input's units);
        /// 0, a negative value, NaN or infinity = off. A tet is refined while its circumradius exceeds 0.75 h (h at the
        /// tet's centroid), so the mean edge is about h and the mesh has about volume / (0.12 h^3) tets. Combines with SizeFunction and GradingFactor (the smallest size at a point wins).
        /// The boundary keeps the wrap's spacing (RelativeAlpha): tets at the fixed surface are not refined below its triangles
        /// (counted in unrefined_bad_tets), and a size below 0.25 * alpha is clamped.
        /// </summary>
        public double TargetEdgeLength = 0;
        /// <summary>
        /// size control: the wanted edge length at a point (absolute), evaluated at the centroid of each tet, serially, so it need not be thread-safe;
        /// null = off. A result that is NaN, not positive or infinite is invalid and means "no size here" (not the finest mesh: a buggy function must not turn into a
        /// run of minutes): the other size options still apply there, and the samples are counted in InvalidSizeSamples. A valid size below 0.25 * alpha is clamped
        /// to it and counted in Counts["size_clamped_tets"]. It must be deterministic for a deterministic result.
        /// </summary>
        public Func<Vector3d, double> SizeFunction = null;
        /// <summary>
        /// size control, automatic: the wanted edge length grows with the distance d to the wrap's boundary, h(p) = (mean edge length of the
        /// wrap's surface) + GradingFactor * d (a scale-free rule: 0.5 roughly doubles the size every 2 boundary spacings away from the surface); 0, a negative value or NaN = off
        /// </summary>
        public double GradingFactor = 0;
        /// <summary>
        /// size control, automatic (docs/algorithms/TET_MESHING.md, Persson 2006): targets edge length CurvatureSizingFactor / k_max(v)
        /// at each valid vertex v of the wrap's surface (k_max = max(|K1|, |K2|) from MeshPrincipalCurvature with 1 smoothing round),
        /// graded into the interior by a 3D Lipschitz field with slope GradingFactor (or 0.5 when GradingFactor &lt;= 0, NaN or infinite),
        /// and clamped below by 0.25 * UsedAlpha. Note that setting GradingFactor also enables surface-distance grading
        /// (mean wrap edge + GradingFactor * d); when multiple size options are active, the smallest size at a point wins.
        /// Vertices with zero or non-finite curvature add no constraint. 0, a negative value, NaN or +infinity = off.
        /// </summary>
        public double CurvatureSizingFactor = 0;
        internal const int CurvatureSmoothingRounds = 1;
        internal const double DefaultCurvatureGrading = 0.5;
        /// <summary>
        /// size control, opt-in (docs/algorithms/TET_MESHING.md): target tetrahedral element count (0 or negative = off, default 0).
        /// Estimates the uniform target edge length h from the empirical volume relation N = 1.43 * V / (0.12 * h^3) (17.12, fitted on
        /// box, sphere, cylinder and standard torus) and adjusts the wrap's effective RelativeAlpha into [min(2, maxRA), maxRA] where
        /// maxRA = min(200, RelativeOffset / 4) so h sits near 0.5 * alpha without mutating caller options. Acts as a global scale s of
        /// the whole size field (TargetEdgeLength, SizeFunction, GradingFactor, CurvatureSizingFactor, MaxCircumradius): attempt 1 runs
        /// at s = 1; if it lands outside [0.5 * TargetTetCount, 2 * TargetTetCount], runs at most one retry scaling the whole field by
        /// s2 = Cbrt(N1 / TargetTetCount) (N(s) ~ N1 * (s1 / s)^3, refined against the wrapped solid volume on open/soup inputs) and keeps
        /// the closer result (Counts["target_tet_count_retry"], Counts["target_tet_count_retry_kept"]). On mid-retry cancellation, restores
        /// the valid first result and returns false with Status = Cancelled. Never raises or silently exceeds MaxSteinerPoints (stops with
        /// PointLimitReached if hit). Requires triangle inputs (on vertex-only meshes it leaves RelativeAlpha unchanged).
        /// </summary>
        public int TargetTetCount = 0;
        internal const double TargetTetEmpiricalFactor = 1.43;
        internal const double RegularTetVolumeCoeff = 0.12;
        internal const double MinTargetRelativeAlpha = 2.0;
        internal const double MaxTargetRelativeAlphaCap = 200.0;
        /// <summary>
        /// size control, opt-in (docs/research/TET_RADIUS_EDGE_AT_SURFACE_2026-11.md, option B): the wrap's surface follows the size options
        /// TargetEdgeLength, SizeFunction, and CurvatureSizingFactor, so that the fixed boundary is not coarser than the wanted interior size next to it. The surface is
        /// never split by the refinement, so a boundary coarser than the size leaves tets above MaxRadiusEdgeRatio at it (unrefined_bad_tets;
        /// measured with benchmarks/TetMeshBenchmark surfprobe: 419 of 76k tets on a sphere at h = diagonal / 40 and the default alpha, 2 of 79k with this option). With the option the wrap is
        /// made once more with a local alpha (MeshAlphaWrap.AlphaField, the field of MaxSurfaceDeviation): BoundaryAlphaPerSize * h at
        /// area-weighted input samples (h the smallest active size from TargetEdgeLength, SizeFunction, and CurvatureSizingFactor at the sample),
        /// graded with a slope of 0.25, never above the uniform alpha and never below max(alpha / 4, 3 offsets)
        ///. With CurvatureSizingFactor, the interior
        /// size field reuses the curvature field built from the uniform wrap when the follow wrap succeeds so boundary and interior match without sharp-edge feedback.
        /// Counts["boundary_size_fine_samples"] says how many samples got a finer alpha;
        /// Counts["boundary_size_wrap_failed"] = 1 if that wrap failed (the uniform wrap is then meshed, and MaxSurfaceDeviation starts from it as without
        /// this option). The wrap keeps the surface angle refinement (SurfaceMinAngleDegrees; without it the boundary triangles get worse and with them the
        /// tets on them). If the result misses the dihedral target, Compute() runs once more with half the gradation, as for MaxSurfaceDeviation
        /// (Counts["local_alpha_retry"]). Combines with MaxSurfaceDeviation: its passes start from these alphas (the smaller alpha wins, preserving
        /// a size floor below alpha / 4), and Counts["local_alpha_fine_samples"] then counts only the samples it refined beyond them.
        /// Off (the default) or without TargetEdgeLength / SizeFunction / CurvatureSizingFactor (GradingFactor already starts at the
        /// wrap's own spacing) or without input triangles: the output as before, bit for bit.
        /// </summary>
        public bool BoundaryFollowsSize = false;
        /// <summary> the wrap's local alpha per unit of wanted size h with BoundaryFollowsSize (calibrated on the four procedural shapes of the research note) </summary>
        internal const double BoundaryAlphaPerSize = 0.6;
        /// <summary> size control: sizes below this many alpha (UsedAlpha) are clamped and counted (a cost guard); 0, a negative value or NaN = 0.25 </summary>
        internal double MinSizeFactor = 0.25;
        /// <summary> size control: the tets of the refinement (before stage 2) at whose centroid SizeFunction gave an invalid value (NaN, not positive or infinite): the function applied no size there (other size options still do). 0 if no size option is set; reset by Compute() </summary>
        public long InvalidSizeSamples;
        /// <summary>
        /// sliver step (Li and Teng 2001): tets with a smallest dihedral angle below this (degrees) are refined too, and a new point
        /// is chosen among candidates near the circumcentre so that its new tets have no dihedral angle below it; 0 = off
        /// (plain circumcentres)
        /// </summary>
        public double SliverDihedralDegrees = 10;
        /// <summary>
        /// the wrap's surface quality refinement (MeshAlphaWrap.RefineMinAngleDegrees: points on the offset surface for facets with a
        /// smaller angle, Chew 1993, Boissonnat and Oudot 2005). The surface is fixed during the tet refinement, so its triangles
        /// bound the tets on it: a larger value gives better boundary tets.
        /// </summary>
        public double SurfaceMinAngleDegrees = 15;
        /// <summary>
        /// peel boundary slivers: a bad inside tet with exactly two surface facets is moved outside (a 2-2 flip of the surface onto
        /// its other two facets) if the new surface edge is not a surface edge yet and the tet touches no input triangle (exact).
        /// The surface stays closed, 2-manifold, intersection-free and around the input; it moves inwards by the sliver's height.
        /// </summary>
        internal bool PeelBoundarySlivers = true;
        /// <summary> threads of the wrap's carving, sharp-feature pass and Stage-1 refinement (MeshAlphaWrap.MaxThreads: 0 = all cores, 1 = one thread); the result is bit-identical for every value </summary>
        public int MaxThreads = 0;
        /// <summary>
        /// stage 2: improve the refined mesh by flips and smoothing (TetMeshImprover, Klingner and Shewchuk 2007): every tet with a
        /// smallest dihedral angle below SliverDihedralDegrees is worked on. Flips never change the boundary triangles; with
        /// BoundarySlideFactor > 0 (the default) boundary vertices move, see there
        /// </summary>
        public bool Improve = true;
        /// <summary>
        /// stage 2 (TET_MESHING.md): edge splits for tets the flips and smoothing leave below SliverDihedralDegrees. An
        /// edge of the tet is split at its midpoint (a boundary edge in place, so the boundary's two triangles become four in their
        /// planes, up to the midpoint's rounding, checked exactly), the new vertex is smoothed, and the split is undone unless the
        /// smallest dihedral angle of the tets around it then strictly increases (Klingner and Shewchuk 2007's insertion with roll-back)
        /// </summary>
        internal bool SplitEdges = true;
        /// <summary>
        /// stage 2: contraction of an edge of a bad tet with an interior end into its other end (the boundary does not change), under
        /// the link condition and only if the smallest dihedral angle of the changed tets strictly increases
        /// </summary>
        internal bool ContractEdges = true;
        /// <summary>
        /// stage 2, opt-in objective on both ends (B. M. Klingner's thesis, ch. 3-5): with a value from 70.6 to below 180, the improver also
        /// works on tets with a largest dihedral angle above it (degrees). The quality of a tet becomes min(smallest dihedral,
        /// SliverDihedralDegrees + MaxDihedralDegrees - largest dihedral), so a tet meets the target exactly when its smallest dihedral
        /// is at least SliverDihedralDegrees and its largest at most MaxDihedralDegrees. The improver first runs on the smallest dihedral
        /// alone (as without the option), then with the objective; there no operation may leave a tet with a smallest dihedral below
        /// min(SliverDihedralDegrees, that of the tets it replaces). So the worst smallest dihedral never ends below
        /// min(SliverDihedralDegrees, the first phase's worst) (measured: no mesh of 500 lost on the min side); single tets can trade
        /// places within that. A target, not a guarantee: tets can be left above it (Targets does not report the largest dihedral;
        /// TetMeshQuality.Measure does). Off (the stage is as without the option): 0 (the default), a negative value, NaN, a value
        /// below 70.6 (no tet has a largest dihedral below 70.53 degrees, so every tet would miss it) and 180 or more (none can).
        /// A target that the shape cannot meet keeps many tets bad and costs time: the second phase stops when passes stall (4 passes that neither lower the number of bad tets nor raise the worst quality by 0.1 degrees, while more than 1 % of the tets are bad; deterministic, Counts["improve_maxdih_stall_stop"] = 1, the result is still a valid mesh with the guard's min-side bound). 4.4k-tet sphere, alpha 40: G = 130 takes 1.5 s, 110 10 s, 100 9 s, 90 and 80 13 s. Needs Improve and a positive SliverDihedralDegrees; the refinement
        /// of stage 1 is unchanged
        /// </summary>
        public double MaxDihedralDegrees = 0;
        internal bool MaxDihedralGuard = true, MaxDihedralStaged = true;
        /// <summary> stage 2: passes over the bad tets, at most (the improvement stops earlier when a pass changes nothing) </summary>
        internal int ImprovePasses = 50;
        /// <summary>
        /// stage 2 (TET_MESHING.md): if tets below SliverDihedralDegrees are left after ImprovePasses, up to this many more
        /// passes with smoothing also along the active-set direction (Freitag, Jones, Plassmann 1995); a mesh that reached the target
        /// is not changed by it. 0: none
        /// </summary>
        internal int RescuePasses = 150;
        /// <summary>
        /// stage 2 (TET_MESHING.md): rescue-only transactional compound passes after standard rescue
        /// (Klingner and Shewchuk 2007, sec. 4.2-4.3). On by default (4), guarded by RescueCompoundMaxBadTets (default 4):
        /// if tets below SliverDihedralDegrees (or failing MaxDihedralDegrees when active) remain after ImprovePasses and
        /// RescuePasses (also runs when RescuePasses is 0), their count does not exceed RescueCompoundMaxBadTets (when
        /// positive), and the run was not cancelled, did not hit MaxImproveVisitsPerVertex, and did not stall under
        /// MaxDihedralStallPasses, each compound pass tries a seed edge split (interior or in-plane boundary) or interior
        /// edge contraction that may dip quality temporarily, followed by bounded cavity-scoped hill climbing, and commits
        /// only if the modified region's worst quality strictly rises without degrading any tet below it (O(cavity)
        /// bit-for-bit rollback otherwise). Respects MaxImproveVisitsPerVertex and MaxDihedralGuard; with MaxDihedralStaged
        /// runs at the end of each phase if bad tets remain within the guard; runs independently of StallStopPasses. Adds
        /// zero work when standard rescue already reaches the target or when more than RescueCompoundMaxBadTets bad tets
        /// remain. 0 or less: off (bit-identical to without it).
        /// </summary>
        internal int RescueCompoundPasses = 4;
        /// <summary>
        /// stage 2 (TET_MESHING.md): maximum number of bad tets remaining after ImprovePasses and RescuePasses
        /// for which RescueCompoundPasses runs (default 4). When more than this many tets remain below SliverDihedralDegrees
        /// (or failing MaxDihedralDegrees when active), compound rescue is skipped with zero compound work (bit-identical to
        /// RescueCompoundPasses = 0); above 4 bad tets compound rescue stays opt-in by raising this cap or setting it to 0 or
        /// less (no cap).
        /// </summary>
        public int RescueCompoundMaxBadTets = 4;
        /// <summary>
        /// stage 2: an opt-in stop for passes that do not converge (#1154: SliverDihedralDegrees 20 to 30 can run all ImprovePasses and RescuePasses,
        /// 78 to 195 s on Thingi10K meshes, while the tets below the target shrink by well under 1 % per pass): end the main passes, and
        /// separately the rescue passes, when this many passes in a row neither lowered the number of tets below SliverDihedralDegrees by 1 % nor
        /// raised the worst smallest dihedral by 0.1 degrees. Counted, never wall-clock, so the result is deterministic and the same for every 2^k scale.
        /// 0 or less: off (the default; the result is bit for bit as without the option). A time/quality trade: it leaves the tets below the target that
        /// were still being worked off (a 10 x 10 x 0.1 plate at floor 30: 10 takes the improver from 130 to 48 s at the same worst angle and 6 % more tets below
        /// the floor; Thingi10K meshes at floor 20 to 30: 1 to 36 % more; small inputs barely gain and can lose 0.01 degrees of the worst angle; TET_MESHING.md),
        /// so it is not the default: use it for slow plate-like inputs where the time matters more than the last slivers. The pass that judges is counted in Counts["improve_passes"] and does not run its operations; Counts["improve_stall_stop"] counts the phases it ended (only then the key exists).
        /// </summary>
        public int StallStopPasses = 0;
        /// <summary>
        /// stage 2: an opt-in work cap over all improvement operations (TET_MESHING.md): at most this many visits of a bad tet (each tries edge
        /// and face removal, contraction, split, smoothing and boundary moves on it) per vertex of the stage-1 mesh, main and rescue passes together.
        /// Counted, never wall-clock, so the result is deterministic and the same for every 2^k scale. When spent the improvement ends (the worst tets are
        /// visited first in each pass) and Counts["improve_work_cap_reached"] = 1 says so (only then the key exists); the run does not fail.
        /// 0, a negative value, NaN or infinity: no cap (the default; the result is bit for bit as before the option). A time/quality trade: it saves time
        /// where the improvement does not converge and leaves more tets below SliverDihedralDegrees there; the measured effect of 5 and the other levels is in benchmarks/TetMeshBenchmark/README.md, "Work cap".
        /// </summary>
        public double MaxImproveVisitsPerVertex = 0;
        /// <summary> (diagnosis, docs/algorithms/TET_MESHING.md) after stage 2, classify the tets left below the target: "diag_*" counts and DiagnosticLines </summary>
        internal bool DiagnoseImprovement = false;
        internal List<string> DiagnosticLines;
        /// <summary>
        /// stage 2: boundary vertices may move by at most this many offsets from their place on the wrap (each move checked exactly:
        /// no input triangle in the swept region, no boundary self-intersection, all tets positive); 0 = the boundary is fixed.
        /// The result's boundary then lies within this band around the wrap surface, and strictly around the input. A band around the surface after peeling:
        /// where PeelBoundarySlivers moved it inwards, single points can be further from the wrap by the height of the peeled slivers (measured: 29 mm for a band of 19 mm).
        /// </summary>
        public double BoundarySlideFactor = 0.5;
        /// <summary>
        /// the floor in units of the wrap's vertex separation min(Offset, Alpha - Offset). Not checked: NaN, 0 or a negative value
        /// turns the floor off (the termination argument below a radius-edge bound of 2 needs it; the work bound still holds), +infinity
        /// refuses every insertion (Success without refinement)
        /// </summary>
        internal double MinFeatureFactor = 0.125;
        /// <summary> stop (status PointLimitReached, result still valid) after this many inserted points </summary>
        public int MaxSteinerPoints = 2000000;
        /// <summary>
        /// work bound of the refinement (docs/algorithms/TET_MESHING.md): stop (status PointLimitReached, result still valid, the
        /// count "work_limit_reached" = 1) after this many trial insertions (the count "trial_insertions", the refinement's unit of work,
        /// kept points and undone ones) per vertex of the wrap, plus 2000. Delaunay refinement is proven to end only for a radius-edge
        /// bound above 2; below about 1.3 it can cascade without end (measured: 370 to 1400 trial insertions per wrap vertex within 25 s and rising,
        /// against at most 2.5 on the default path and 7.2 for the slowest terminating runs, at radius-edge 1.1 to 1.3; measured at the default
        /// sliver and floor settings: more candidate points per split (a larger SliverDihedralDegrees) cost up to 30 trials per split, so such a run can reach the bound
        /// sooner and then reports it; raise this value or set it to 0 for it). Not used with a size
        /// bound (MaxCircumradius positive and finite: the point count then follows the volume, not the wrap); 0, a negative value or NaN turns it off. Targets says what was reached.
        /// </summary>
        public double MaxTrialInsertionsPerWrapVertex = 48;
        public Func<bool> CancelF = NeverCancel;
        static readonly Func<bool> NeverCancel = () => false;
        // null if the caller set none: then the exact booleans need no second thread
        Func<bool> cancel_or_null() { return CancelF == NeverCancel ? null : CancelF; }

        public enum TetStatus
        {
            Success = 0,
            /// <summary> the alpha wrap did not give a result (WrapStatus says why) </summary>
            WrapFailed = 1,
            /// <summary> MaxSteinerPoints or the work bound (MaxTrialInsertionsPerWrapVertex, Counts "work_limit_reached") reached: Result is valid but not fully refined </summary>
            PointLimitReached = 2,
            Cancelled = 3,
            /// <summary>
            /// the input has an enclosed cavity: a closed shell nested inside another with the opposite orientation (a hollow solid). The
            /// wrap would fill it (one boundary shell around the outer one), so it is refused unless FillEnclosedCavities is true; Error names the
            /// components, Result is null (the wrap does not run: Wrap is null, WrapStatus says nothing). Checked before the wrap on a finite
            /// input (non-finite coordinates stay the wrap's InvalidInput), so it takes precedence over the wrap's other refusals (eg an input
            /// outside its coordinate range). A cancel (CancelF) during the check gives Cancelled. Meshing the cavity as a hole is a roadmap item
            /// </summary>
            CavityInput = 4,
            /// <summary> Result is a valid mesh but does not follow the input: it is above MaxVolumeError, MaxWholeDistance or MaxRelativeDistance, or misses RequireSameTopology or RequireSameSolid (Error and Fidelity say which). Only with one of them </summary>
            InputNotFollowed = 5,
            /// <summary> KeepInputSurface: the input is empty, open, not consistently oriented, has crossing, touching or degenerate faces, or is too large (Error says which); Result is null. Also returned without a wrap fallback (all methods) when a closed shell has more than one third of its area turned against the rest and lies in, contains or crosses another shell </summary>
            InputNotSupported = 6,
            /// <summary> KeepInputSurface: the edges of the input need more split points than the work limit allows; Result is null. Counted, not timed </summary>
            WorkLimitReached = 7,
            /// <summary> KeepInputSurface: a face of the input could not be recovered, or the mesh is not valid in doubles (Error says which); Result is null </summary>
            SurfaceNotKept = 8,
            /// <summary> MeshEnvelopeTetrahedralization only: a dihedral angle below 1 degree, or more than 1 % of the tets below 5; Result has the tets </summary>
            TetsTooFlat = 9
        }

        /// <summary>
        /// the largest volume error of a Success as a fraction of the input's volume (default 0.05 = 5 %, owner 2026-12-22); 0, a negative value, NaN or infinity = no limit
        /// (with RequireSameTopology = false too: the first try as it is, and Success then says nothing about the input). The tets fill the alpha wrap, which fills everything narrower than alpha and adds an offset on
        /// every side: at the default alpha most CAD parts are above 5 %. Above the limit Compute() tries again with a finer wrap (FidelityRetries) and, if no
        /// try is below it, returns false with InputNotFollowed and the try with the smallest error in Result. The error is TetMeshFidelity.VolumeError.
        /// </summary>
        public double MaxVolumeError = 0.05;
        /// <summary>
        /// the largest distance between the surfaces of a Success over the input's bounding box diagonal (0.02 = 2 %), at the vertices of both (TetMeshFidelity.SurfaceDistance); 0, a
        /// negative value, NaN or infinity = no limit (the default). It sees a filled pocket or hole that is too small for MaxVolumeError. Finer tries and status as there
        /// </summary>
        public double MaxRelativeDistance = 0;
        /// <summary>
        /// a Success has the through holes and the separate parts of the input (TetMeshFidelity.Topology is not Different; default true, owner 2026-12-22, #2964; with false it is not checked). An input where that cannot be
        /// compared passes. Finer tries and status as for MaxVolumeError
        /// </summary>
        public bool RequireSameTopology = true;
        /// <summary>
        /// where faces of the input cross, RequireSameTopology compares nothing, and for several shells its sums can hide a lost body. true (default): Fidelity.SolidTopology says for the result whether its parts, through holes and hollow spaces are those of the
        /// input's solid, and ShapeNote what differs or why it could not be checked. It costs an exact boolean of such an input, crossing or of several shells. The tets and the status are the same with and without it. Not used if no limit is set
        /// </summary>
        public bool CheckCrossingInput = true;
        /// <summary>
        /// true: a Success also has the parts, through holes and hollow spaces of the input's solid where faces of the input cross (TetMeshFidelity.SolidTopology is not Different). An input where that cannot be checked
        /// passes. Finer tries and status as for MaxVolumeError. false: only reported (CheckCrossingInput). Until it is set it is the same as RequireSameTopology, so true by default (owner 2026-12-27, #2964)
        /// </summary>
        public bool RequireSameSolid { get { return same_solid ?? RequireSameTopology; } set { same_solid = value; } }
        bool? same_solid;
        /// <summary>
        /// true: Fidelity.WholeSurfaceDistance says how far the surfaces of the result and the input are apart, between their vertices too, also if MaxWholeDistance is off (with that limit it is always
        /// measured). Only reported: the tets and the status are the same with and without it. Not used if no limit is set. Default false.
        /// A value up to 2 % of the diagonal (or MaxWholeDistance) can count faces inside the input or in slits of no width, which makes it too large but not above that
        /// </summary>
        public bool MeasureDistance = false;
        /// <summary>
        /// the largest distance between the whole surfaces of a Success over the input's bounding box diagonal (0.02 = 2 %), between their vertices too (TetMeshFidelity.WholeSurfaceDistance); 0, a negative value, NaN or
        /// infinity = no limit. It sees a groove or a gap that the wrap fills although no vertex is far away. Finer tries and status as for MaxVolumeError. A larger value lets more pass.
        /// Until it is set it is 0.02 (owner 2026-12-27, #2964), or 0 if neither MaxVolumeError, MaxRelativeDistance nor RequireSameTopology is on: who has turned the limits off gets the first try as it is.
        /// Until it is set, tets of SurfaceTolerance may be up to twice that tolerance away, if this is more
        /// </summary>
        public double MaxWholeDistance { get { return whole_distance ?? (LimitOn(MaxVolumeError) || LimitOn(MaxRelativeDistance) || RequireSameTopology ? 0.02 : 0); } set { whole_distance = value; } }
        double? whole_distance;
        /// <summary>
        /// the finer tries if the result misses one of these limits, 0 to 3 (default 3): RelativeAlpha times 2.5 and RelativeOffset times 4, then times 5 and 25/3 (from the
        /// defaults 100 / 2400 and 200 / 5000), about 6 and 23 times the tets. The third is for thin
        /// walls: the size of the second with a finer offset, and it runs only if the volume alone is missed and most of the error comes from the offset. Counts["fidelity_retries"] says how many ran; the options themselves are not changed.
        /// Not used with TargetTetCount (which sets the size itself) or for an input that encloses next to nothing (a sheet)
        /// </summary>
        public int FidelityRetries = 3;

        public TetStatus Status;
        /// <summary> the whole reason after a false Compute() (eg CavityInput: which component encloses which; "cancelled"), also with PointLimitReached, where Result is valid; null otherwise </summary>
        public string Error;
        /// <summary>
        /// an input with an enclosed cavity (a closed inward shell inside an outward one, MeshPostRepairCleanup's nesting test) is refused with
        /// CavityInput by default: the alpha wrap sees only the outer surface, so the tets would fill the cavity. true: it is meshed as
        /// before, the cavity filled (the result is the solid of the outer shell)
        /// </summary>
        public bool FillEnclosedCavities = false;
        public MeshAlphaWrap.WrapStatus WrapStatus;
        /// <summary>
        /// the wrap of the last Compute(); its Result is the boundary of Result triangle by triangle if PeelBoundarySlivers is false
        /// (with peeling: the same vertices, some triangles flipped; see the class summary)
        /// </summary>
        public MeshAlphaWrap Wrap;
        public TetMesh3 Result;
        /// <summary>
        /// the quality targets checked on Result (TET_MESHING.md, P5(a)): the minimum dihedral angle target is
        /// SliverDihedralDegrees (0 = off), the radius-edge target MaxRadiusEdgeRatio. Counts and flags are measured on the output
        /// (TetMeshQuality.CheckTargets), not assumed from the method: stage 1 leaves tets whose circumcentre lies beyond the fixed
        /// surface (unrefined_bad_tets) and stage 2 is hill climbing, so the flags can be false. null if Compute() gave no Result.
        /// </summary>
        public TetTargetReport Targets;
        /// <summary>
        /// how far Result is from the input: volume drift and vertex distances, see TetMeshFidelity. Success does not bound it.
        /// null if Compute() gave no Result.
        /// </summary>
        public TetMeshFidelity Fidelity { get; private set; }
        /// <summary> tet_splits (inserted points), refused_floor, refused_surface (undone: the cavity reached the surface), unrefined_bad_tets </summary>
        public Dictionary<string, long> Counts = new Dictionary<string, long>();
        /// <summary> the alpha, offset and feature floor of the wrap the tets were built on; 0 when the wrap failed or was cancelled </summary>
        public double UsedAlpha, UsedOffset, UsedFloor;

        public MeshTetrahedralization(DMesh3 mesh)
        {
            Mesh = mesh;
        }

        double targetAlphaOverride, targetEdgeOverride, targetSizeScale = 1.0, targetFirstAlpha;
        /// <summary> (tests/benchmarks) tet count of attempt 1 when TargetTetCount &gt; 0; 0 otherwise </summary>
        internal int TargetTetCountFirstRun;
        double gradation = LocalAlphaGradation;
        long localAlphaPasses, localFineSamples;
        bool localRan;
        long localWrapFailedStatus;
        /// <summary> (tests) a point limit for every refined wrap (the passes of MaxSurfaceDeviation and the wrap of BoundaryFollowsSize), to force their
        /// failure; 0 = the wrap's default. SizeWrapMaxSteinerPoints, if above 0, replaces it for the BoundaryFollowsSize wrap alone </summary>
        internal int LocalWrapMaxSteinerPoints;
        /// <summary> (tests) a point limit for the BoundaryFollowsSize wrap alone (0 = LocalWrapMaxSteinerPoints) </summary>
        internal int SizeWrapMaxSteinerPoints;
        /// <summary> (tests) the gradation slope of the first run and of the retry (0 if there was none) </summary>
        internal double GradationFirst, GradationRetry;
        bool localCancelled;
        // (of the input, for one Compute(): the finer tries and the checks ask for the same ones)
        TetInputStructures shared;
        internal bool KeepInputStructures = true; internal int InputStructuresBuilt;       // (tests)
        // Tries whose wrap alone proves that they miss MaxVolumeError are not meshed and not measured. The wrap encloses the input, whose edges are used equally often in both directions (TetMeshFidelity.LargestVolume). The volume of the solid (where the winding number is not 0) is at
        // most the integral of the winding number's size, and that at most the sum of the parts' own volumes, taken positive, if no part winds both ways. So the wrap's volume over that sum is a lower
        // bound of 1 + the error. The tets are smaller than the wrap by the peeled slivers (#2964, 100 models: 0.1 points at errors below 10 %, 2 points at 80 %; more at coarser sizes), hence the margin
        // and the largest limit. The last wrap size is always meshed and judged, so the bound decides no refusal and no success.
        // A part that winds both ways (twisted through itself) makes the bound too high. Only a part that crosses itself can; for such an input, or one whose vertices are doubled, samples of a wrap say
        // how much too high it can be, for the finer tries too, and a try is skipped only if it is above the limit even so
        internal bool SkipFarTries = true; internal int FarTriesSkipped, FarTriesSampled, FarTriesMadeUp;       // (tests)
        FarTries far; int triesMissed;
        // by how much the solid can be larger than the volume a wrap's error is relative to, if the samples of the wrap give excess with that scatter
        internal static double LargerThan(double error, double excess, double scatter) { return excess > scatter ? Math.Max(0, (1 + error) / (1 + excess - scatter) - 1) : double.PositiveInfinity; }
        internal double FarTriesFromAlpha = 40, FarTriesFromOffset = 600;       // (tests: coarser)
        internal int MaxFinerWrapTriangles = 400000;        // (the largest of 100 random models had below 330,000)
        internal int MaxFinerPoints = 400000;               // (points of the refinement: about 2.4 million tets, four times the largest of the 100)
        internal bool StopAtOpenings = true;                // (tests: off, the tries are meshed and judged)

        bool ComputeCanonical()
        {
            if (KeepInputSurface) return ComputeKeepSurface();
            // with CreaseAngleDegrees the wrap, the feature pass and the recovery run on a copy of the input in a canonical numbering: they are
            // chaotic in the vertex and triangle id order (the recovery fails for some orders of the same geometry, #2442), so the result then
            // depends only on the geometry. Without the option the input is used as it is (the output as before bit for bit).
            if (CreaseAngleDegrees > 0 && !double.IsInfinity(CreaseAngleDegrees) && Mesh != null && Mesh.TriangleCount > 0) {
                DMesh3 given = Mesh;
                Mesh = MeshCanonicalOrder.Copy(given);
                try { return ComputeCore(); }
                finally { Mesh = given; }
            }
            return ComputeCore();
        }

        bool ComputeCore()
        {
            Error = null;
            // (non-finite coordinates are the wrap's InvalidInput, as before: the detection runs on a finite input only)
            if (Mesh != null && Mesh.TriangleCount > 0 && Mesh.VertexIndices().All(v => Mesh.GetVertex(v).IsFinite)) {
                DMesh3 closed = TetMeshFidelity.welded(Mesh);
                if (CancelF()) {
                    ResetNotStarted();
                    Status = TetStatus.Cancelled;
                    return false;
                }
                if (closed.IsClosed() && MeshRepairMetrics.InconsistentlyOrientedEdges(closed) > 0) {
                    MeshEnvelopeTetrahedralization.OrientClosedShells(closed, out _, out string orientRefusal);
                    if (orientRefusal != null) {
                        ResetNotStarted();
                        Status = TetStatus.InputNotSupported;
                        Error = orientRefusal;
                        return false;
                    }
                }
            }
            if (!FillEnclosedCavities && Mesh != null && Mesh.TriangleCount > 0 && Mesh.VertexIndices().All(v => Mesh.GetVertex(v).IsFinite)) {
                List<(int[] Cavity, int[] Encloser)> cavities = MeshPostRepairCleanup.FindEnclosedCavities(Mesh);
                // (the detection costs about 2.5 s on a hollow sphere of 2.1M triangles and grows with the square of the nested shells, as
                // FindInvertedComponents: a cancel set meanwhile is honoured before the wrap starts)
                if (CancelF()) {
                    ResetNotStarted();
                    Status = TetStatus.Cancelled;
                    return false;
                }
                if (cavities.Count > 0) {
                    ResetNotStarted();
                    Counts = new Dictionary<string, long> { ["enclosed_cavities"] = cavities.Count };
                    var (cav, enc) = cavities[0];
                    Error = cavities.Count + " enclosed cavit" + (cavities.Count == 1 ? "y" : "ies") + ": the closed component of " + cav.Length
                        + " triangles (first triangle " + cav.Min() + ", box " + Box(Mesh, cav) + ") is a cavity of the one of " + enc.Length
                        + " triangles (first triangle " + enc.Min() + ", box " + Box(Mesh, enc) + "); the tets would fill it (FillEnclosedCavities)";
                    Status = TetStatus.CavityInput;
                    return false;
                }
            }
            targetAlphaOverride = 0; targetEdgeOverride = 0; targetSizeScale = 1.0; targetFirstAlpha = 0; TargetTetCountFirstRun = 0;
            if (TargetTetCount <= 0 || !EstimateDimensionlessVolume(Mesh, FillEnclosedCavities, out double phi, out double diagUnit, out int scaleExp, out bool exactVol))
                return ComputeWithLocalRetry();
            try {
                double maxRA = RelativeOffset > 0 && !double.IsInfinity(RelativeOffset)
                    ? Math.Min(MaxTargetRelativeAlphaCap, RelativeOffset / 4.0)
                    : MaxTargetRelativeAlphaCap;
                double minRA = Math.Min(MinTargetRelativeAlpha, maxRA);
                double hRel1 = Cbrt(TargetTetEmpiricalFactor * phi / (RegularTetVolumeCoeff * (double)TargetTetCount));
                double ra1 = TargetRelativeAlpha(hRel1, minRA, maxRA);
                double hAbs1 = ExactPoint3.ScaleB(hRel1 * diagUnit, scaleExp);
                targetAlphaOverride = ra1;
                targetEdgeOverride = hAbs1;
                targetSizeScale = 1.0;
                bool ok1 = ComputeWithLocalRetry();
                if (Status == TetStatus.Cancelled || Result == null)
                    return ok1;
                int n1 = Result.Tets.Count;
                TargetTetCountFirstRun = n1;
                double lo = 0.5 * TargetTetCount, hi = 2.0 * TargetTetCount;
                if (n1 >= lo && n1 <= hi)
                    return ok1;
                // Never retry finer after hitting MaxSteinerPoints or work limit below target.
                if (Status == TetStatus.PointLimitReached && n1 < TargetTetCount)
                    return ok1;
                bool hasOtherSize = (TargetEdgeLength > 0 && !double.IsInfinity(TargetEdgeLength))
                    || SizeFunction != null
                    || (CurvatureSizingFactor > 0 && !double.IsInfinity(CurvatureSizingFactor))
                    || (GradingFactor > 0 && !double.IsInfinity(GradingFactor))
                    || (MaxCircumradius > 0 && !double.IsInfinity(MaxCircumradius));
                double minSize = (MinSizeFactor > 0 ? MinSizeFactor : 0.25) * UsedAlpha;
                double scale = n1 > 0 ? Cbrt((double)n1 / (double)TargetTetCount) : 0.5;
                double hRel2 = hRel1 * scale;
                if (!exactVol && !hasOtherSize) {
                    // For open/soup inputs, attempt 1 used a bounding-box volume guess; refine using the wrapped solid's actual volume.
                    double vWrapUnit = TetMeshVolumeUnit(Result, scaleExp);
                    double d3 = diagUnit * diagUnit * diagUnit;
                    if (vWrapUnit > 0 && !double.IsInfinity(vWrapUnit) && d3 > 0) {
                        double phiWrap = Math.Max(1e-6, Math.Min(1.0, vWrapUnit / d3));
                        double hRelVol = Cbrt(TargetTetEmpiricalFactor * phiWrap / (RegularTetVolumeCoeff * (double)TargetTetCount));
                        if (n1 < lo && hRelVol < hRel2) hRel2 = hRelVol;
                        else if (n1 > hi && hRelVol > hRel2) hRel2 = hRelVol;
                        if (hRel1 > 0) scale = hRel2 / hRel1;
                    }
                }
                double ra2 = TargetRelativeAlpha(hRel2, minRA, maxRA);
                double hAbs2 = ExactPoint3.ScaleB(hRel2 * diagUnit, scaleExp);
                // Skip retry when no other size field is active and both alpha and h are already saturated at the clamp.
                if (!hasOtherSize && n1 > hi && ra1 == minRA && ra2 == minRA && hAbs1 >= UsedAlpha)
                    return ok1;
                if (!hasOtherSize && n1 < lo && ra1 == maxRA && ra2 == maxRA && hAbs1 <= minSize)
                    return ok1;

                var first = (Result, Targets, Counts, Status, WrapStatus, Wrap, UsedAlpha, UsedOffset, UsedFloor, InvalidSizeSamples, DiagnosticLines, LastWorkStats, localAlphaPasses, localFineSamples, localRan, RetryFirstWorstMinDihedral, GradationFirst, GradationRetry, ok1);
                targetFirstAlpha = UsedAlpha;
                targetAlphaOverride = ra2;
                targetEdgeOverride = hAbs2;
                targetSizeScale = scale;
                bool ok2 = ComputeWithLocalRetry();
                if (Status == TetStatus.Cancelled) {
                    // Preserve the valid first result while honestly reporting Cancelled.
                    (Result, Targets, Counts, _, WrapStatus, Wrap, UsedAlpha, UsedOffset, UsedFloor, InvalidSizeSamples, DiagnosticLines, LastWorkStats, localAlphaPasses, localFineSamples, localRan, RetryFirstWorstMinDihedral, GradationFirst, GradationRetry, _) = first;
                    Status = TetStatus.Cancelled;
                    Counts["target_tet_count_retry"] = 1;
                    return false;
                }
                bool keepSecond = Result != null && Targets != null && (Status == TetStatus.Success || Status == first.Item4)
                    && RatioError(Result.Tets.Count, TargetTetCount) < RatioError(n1, TargetTetCount);
                if (keepSecond) {
                    Counts["target_tet_count_retry"] = 1; Counts["target_tet_count_retry_kept"] = 1;
                    return ok2;
                }
                (Result, Targets, Counts, Status, WrapStatus, Wrap, UsedAlpha, UsedOffset, UsedFloor, InvalidSizeSamples, DiagnosticLines, LastWorkStats, localAlphaPasses, localFineSamples, localRan, RetryFirstWorstMinDihedral, GradationFirst, GradationRetry, ok1) = first;
                Counts["target_tet_count_retry"] = 1;
                return ok1;
            } finally {
                targetAlphaOverride = 0; targetEdgeOverride = 0; targetSizeScale = 1.0; targetFirstAlpha = 0;
            }
        }

        bool ComputeWithLocalRetry()
        {
            gradation = LocalAlphaGradation;
            RetryFirstWorstMinDihedral = double.NaN; GradationFirst = gradation; GradationRetry = 0;
            bool ok = ComputeOnce();
            bool graded = (localRan && localFineSamples > 0) || (sizeRan && sizeFineSamples > 0 && !sizeWrapFailed);
            if (!graded || !Improve || Result == null || Targets == null || Targets.MinDihedralMet)
                return ok;
            // keep the first run, try the smoother field
            var first = (Result, Targets, Counts, Status, WrapStatus, Wrap, UsedAlpha, UsedOffset, UsedFloor, InvalidSizeSamples, DiagnosticLines, LastWorkStats, localAlphaPasses, localFineSamples, localRan, ok);
            RetryFirstWorstMinDihedral = Targets.WorstMinDihedral;
            gradation = LocalAlphaGradation / 2;
            GradationRetry = gradation;
            bool ok2 = ComputeOnce();
            if (Status == TetStatus.Cancelled) return ok2;        // cancelled during the retry: cancelled, not the first result
            bool keepSecond = Result != null && Targets != null && (Status == TetStatus.Success || Status == first.Item4)
                && (Targets.MinDihedralMet || Targets.WorstMinDihedral > first.Item2.WorstMinDihedral);
            if (keepSecond) {
                Counts["local_alpha_retry"] = 1; Counts["local_alpha_retry_kept"] = 1;
                return ok2;
            }
            (Result, Targets, Counts, Status, WrapStatus, Wrap, UsedAlpha, UsedOffset, UsedFloor, InvalidSizeSamples, DiagnosticLines, LastWorkStats, localAlphaPasses, localFineSamples, localRan, ok) = first;
            Counts["local_alpha_retry"] = 1;
            return ok;
        }
        // the state of a run that did not start (a refusal or a cancel before the wrap): none of an earlier run is kept
        void ResetNotStarted()
        {
            Result = null; Targets = null; Wrap = null; WrapStatus = MeshAlphaWrap.WrapStatus.Success;
            UsedAlpha = UsedOffset = UsedFloor = 0; InvalidSizeSamples = 0; DiagnosticLines = null;
            RetryFirstWorstMinDihedral = double.NaN; GradationFirst = GradationRetry = 0; TargetTetCountFirstRun = 0;
            sizeAlphas = null; sizeCurvField = null;
            Counts = new Dictionary<string, long>();
            LastWorkStats = default;
        }

        static string Box(DMesh3 m, int[] tris)
        {
            var b = AxisAlignedBox3d.Empty;
            foreach (int t in tris) b.Contain(m.GetTriBounds(t));
            System.Globalization.CultureInfo ic = System.Globalization.CultureInfo.InvariantCulture;
            return "[" + b.Min.x.ToString("G6", ic) + ", " + b.Min.y.ToString("G6", ic) + ", " + b.Min.z.ToString("G6", ic) + "] to ["
                + b.Max.x.ToString("G6", ic) + ", " + b.Max.y.ToString("G6", ic) + ", " + b.Max.z.ToString("G6", ic) + "]";
        }

        /// <summary> (tests) the smallest dihedral angle of the first run, when Compute() ran a second time with a smoother field </summary>
        internal double RetryFirstWorstMinDihedral;

        bool ComputeOnce()
        {
            creaseCounts = new Dictionary<string, long>();
            localAlphaPasses = 0; localFineSamples = 0; localCancelled = false; localRan = false; localWrapFailedStatus = 0;
            sizeAlphas = null; sizeCurvField = null; sizeFineSamples = 0; sizeWrapFailed = false; sizeRan = false;
            Result = null;
            UsedAlpha = UsedOffset = UsedFloor = 0;     // set once the wrap succeeded: a failed run keeps none of an earlier one (#1786)
            Targets = null;
            InvalidSizeSamples = 0;
            DiagnosticLines = null;
            Counts = new Dictionary<string, long>();
            LastWorkStats = default;
            bool local = MaxSurfaceDeviation > 0 && !double.IsInfinity(MaxSurfaceDeviation) && Mesh != null && Mesh.TriangleCount > 0;
            // (the surface angle refinement adds short edges where alpha changes: not with a local alpha)
            double surfaceAngle = local ? 0 : SurfaceMinAngleDegrees;
            MeshAlphaWrap ready = far?.Ready, wrap = ready ?? MakeWrap(null, surfaceAngle);
            bool ok = ready != null || wrap.Compute();
            Wrap = wrap;
            WrapStatus = wrap.Status;
            if (!ok || wrap.Status != MeshAlphaWrap.WrapStatus.Success) {
                Status = wrap.Status == MeshAlphaWrap.WrapStatus.Cancelled ? TetStatus.Cancelled : TetStatus.WrapFailed;
                return false;
            }
            sizeAlphas = null; sizeCurvField = null; sizeFineSamples = 0; sizeWrapFailed = false; sizeRan = false;
            bool hasSizeForBoundary = (TargetEdgeLength > 0 && !double.IsInfinity(TargetEdgeLength))
                || SizeFunction != null
                || (CurvatureSizingFactor > 0 && !double.IsInfinity(CurvatureSizingFactor));
            if (BoundaryFollowsSize && Mesh != null && Mesh.TriangleCount > 0 && hasSizeForBoundary) {
                sizeRan = true;
                if (!FollowSize(ref wrap, surfaceAngle)) {
                    Wrap = wrap;
                    WrapStatus = wrap.Status;
                    Status = TetStatus.Cancelled;
                    return false;
                }
            }
            localRan = local;
            if (local && !RefineAlpha(ref wrap, surfaceAngle)) {
                Wrap = wrap;
                WrapStatus = wrap.Status;
                Status = wrap.Status == MeshAlphaWrap.WrapStatus.Cancelled || localCancelled ? TetStatus.Cancelled : TetStatus.WrapFailed;
                return false;
            }
            Wrap = wrap;
            WrapStatus = wrap.Status;
            UsedAlpha = wrap.UsedAlpha; UsedOffset = wrap.UsedOffset;
            UsedFloor = MinFeatureFactor * Math.Min(UsedOffset, UsedAlpha - UsedOffset);
            if (stopFinerTry != null && (finerTryStopped = stopFinerTry(wrap.Result)) != null) { Status = TetStatus.WrapFailed; return false; }     // (FollowInput keeps the try before)
            if (far != null && far.Skip(wrap, this)) { Status = TetStatus.WrapFailed; return false; }
            Delaunay3 dt = null;
            bool creaseOn = CreaseAngleDegrees > 0 && !double.IsInfinity(CreaseAngleDegrees) && Mesh != null && Mesh.TriangleCount > 0;
            if (creaseOn) {
                dt = FeaturedTriangulation(wrap);
                if (CancelF()) { Status = TetStatus.Cancelled; return false; }
            }
            if (dt == null) {
                dt = wrap.Triangulation.Clone();
                dt.RefinementSupport = true;
                foreach (int c in dt.CellIndices())
                    dt.SetCellLabel(c, wrap.IsInsideCell(c) ? 1 : 0);
            }
            // the work bound is off only with an active size bound; NaN or +infinity is no size bound (the Refiner never refines for it), so
            // the bound stays on (it was off for them, and a radius-edge bound below 1.3 then ran to MaxSteinerPoints, #1786)
            bool sizeBound = MaxCircumradius > 0 && !double.IsInfinity(MaxCircumradius);
            double effMaxCircumradius = sizeBound && targetSizeScale != 1.0 ? targetSizeScale * MaxCircumradius : MaxCircumradius;
            double workLimit = MaxTrialInsertionsPerWrapVertex > 0 && !sizeBound ? MaxTrialInsertionsPerWrapVertex * dt.VertexCount + 2000 : double.PositiveInfinity;
            var r = new Refiner(dt, UsedFloor, MaxRadiusEdgeRatio, effMaxCircumradius, SliverDihedralDegrees, firstAlpha > 0 ? Math.Min(MaxSteinerPoints, MaxFinerPoints) : MaxSteinerPoints, CancelF) {
                TrialLimit = workLimit,
                Input = PeelBoundarySlivers ? Mesh : null, Shared = shared,
                UseFastPreview = UseFastRefiner,
                MaxThreads = MaxThreads };
            if (BuildSizeField(wrap, out SizeField field)) {
                r.SizeAt = field;
                // (a finer try keeps the smallest size of the first: it is about the surface, and the tets inside grow with the third power)
                r.MinSize = (MinSizeFactor > 0 ? MinSizeFactor : 0.25) * Math.Max(UsedAlpha, firstAlpha);
                if (workLimit < double.PositiveInfinity) r.TrialsPerSizeSplit = MaxTrialInsertionsPerWrapVertex;   // a point inserted for the size counts like a wrap vertex
            }
            TetStatus st = r.Run();
            LastWorkStats = r.WorkStats;
            Status = st;
            if (st == TetStatus.Cancelled) {
                foreach (var kv in r.Counts) Counts[kv.Key] = kv.Value;
                return false;
            }
            Result = r.Extract();
            Counts["unrefined_bad_tets"] = r.CountBadInside();
            if (sizeRan) { Counts["boundary_size_fine_samples"] = sizeFineSamples; if (sizeWrapFailed) Counts["boundary_size_wrap_failed"] = 1; }   // only with the option
            if (localRan) { Counts["local_alpha_passes"] = localAlphaPasses; Counts["local_alpha_fine_samples"] = localFineSamples; if (localWrapFailedStatus != 0) { Counts["local_alpha_wrap_failed"] = 1; Counts["local_alpha_wrap_failed_status"] = localWrapFailedStatus; } }   // only then: the default counts do not change
            if (r.SizeAt != null) { r.CountClamped(); InvalidSizeSamples = r.InvalidTets; }
            foreach (var kv in r.Counts) Counts[kv.Key] = kv.Value;
            foreach (var kv in creaseCounts) Counts[kv.Key] = kv.Value;
            if (r.WorkLimitHit) Counts["work_limit_reached"] = 1;                  // only then: the default path's counts do not change
            if (Improve && SliverDihedralDegrees > 0) {
                TetMeshImprover imp = Improver(SliverDihedralDegrees);
                imp.Run();
                if (DiagnoseImprovement) { imp.Diagnose(); DiagnosticLines = imp.DiagnosticLines; }
                Result = imp.Result();
                foreach (var kv in imp.Counts) Counts["improve_" + kv.Key] = kv.Value;
                if (CancelF()) { Status = TetStatus.Cancelled; Result = null; return false; }
            }
            Targets = TetMeshQuality.CheckTargets(Result, SliverDihedralDegrees, MaxRadiusEdgeRatio);
            return st == TetStatus.Success;
        }

        // the improvement of Result with the options of this instance, towards target
        TetMeshImprover Improver(double target)
        {
            var imp = new TetMeshImprover(Result) { TargetDegrees = target, CancelF = CancelF };
            if (TetMeshImprover.ObjectiveActive(MaxDihedralDegrees)) { imp.MaxDihedralDegrees = MaxDihedralDegrees; imp.MaxDihedralGuard = MaxDihedralGuard; imp.MaxDihedralStaged = MaxDihedralStaged; }
            if (BoundarySlideFactor > 0 && Mesh.TriangleCount > 0) {
                imp.InputTree = shared.Tree(Mesh);
                imp.BoundarySlideLimit = BoundarySlideFactor * UsedOffset;
            }
            imp.MaxPasses = ImprovePasses;
            imp.RescuePasses = RescuePasses;
            imp.RescueCompoundPasses = RescueCompoundPasses;
            imp.RescueCompoundMaxBadTets = RescueCompoundMaxBadTets;
            imp.StallStopPasses = StallStopPasses;
            imp.Contraction = ContractEdges;
            imp.Insertion = SplitEdges;
            if (MaxImproveVisitsPerVertex > 0 && !double.IsInfinity(MaxImproveVisitsPerVertex))
                imp.MaxVisits = (long)Math.Min(Math.Ceiling(MaxImproveVisitsPerVertex * Result.Vertices.Count), long.MaxValue / 2);
            return imp;
        }

        /// <summary> (tests/diagnostics) fast read-only DFS preview + branch-and-bound + parallel ring evaluation; false runs the legacy Insert/UndoLastInsert path </summary>
        internal bool UseFastRefiner = true;
        /// <summary>
        /// (tests/diagnostics) internal Stage-1 refinement work counters from the last Compute().
        /// Under parallel execution (MaxThreads != 1), Pass 2 CavityCalls / CavitySizeTotal / InSphereCallsTotal
        /// can vary slightly with thread scheduling because lock-free sharedBestBits pruning is timing-dependent
        /// (the resulting TetMesh3 and Counts remain bit-for-bit deterministic).
        /// </summary>
        internal RefinerWorkStats LastWorkStats;

        // counts of the crease option, merged into Counts after the reset of the run
        Dictionary<string, long> creaseCounts = new Dictionary<string, long>();
    }
}
