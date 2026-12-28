// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using g3;

namespace gs
{
    /// <summary>
    /// Alpha wrapping with an offset (Portaneri, Rouxel-Labbé, Hemmer, Cohen-Steiner, Alliez, "Alpha Wrapping
    /// with an Offset", ACM TOG 2022): a closed, oriented, 2-manifold surface without self-intersections that
    /// strictly encloses any input: triangle soups, open or non-manifold meshes, degenerate triangles, point
    /// clouds. The result is computed, not repaired, so it does not depend on the input being valid.
    ///
    /// The method refines and carves a 3D Delaunay triangulation (Delaunay3), starting from a box around the
    /// input. A ball of radius Alpha "flows" in from outside through Delaunay facets it fits through (the smallest
    /// empty ball through the facet's vertices, the paper's Phi(f), larger than Alpha; TraverseByEmptyBall); a cell it
    /// reaches is carved (marked outside), unless
    ///   1. the Voronoi edge dual to the facet crosses the offset surface (the points at distance Offset from
    ///      the input): its first crossing, coming from outside, is inserted as a Steiner point;
    ///   2. the cell intersects the input: the projection of its circumcenter onto the offset surface is
    ///      inserted;
    ///   3. (not in the paper) the ball would come out behind a gap of the input narrower than itself: see GuardNarrowPassages.
    /// The result is the boundary between the outside and the remaining cells, made manifold by moving
    /// outside cells around non-manifold edges and vertices to the inside.
    ///
    /// Guarantees (with the exact predicates of Delaunay3; the result vertices are the triangulation vertices,
    /// no rounding; with a moved input, see CenterInput, they hold exactly in the centred frame, and Result is moved back by rounding:
    /// closed and manifold stay, but the exactly tested parts below (no self-intersection, no contact, the margin, the Hausdorff
    /// bound of SnapReport) hold up to that rounding):
    ///   - closed, consistently oriented (outwards), 2-manifold, no self-intersections;
    ///   - the input is strictly inside: no outside cell comes closer than 1e-6 * Offset to it (the margin of
    ///     the floating-point distance tests);
    ///   - no triangle of the result touches or crosses a triangle of the input (exact tests; measured: 0 of 2.67M triangles
    ///     on 20 Thingi10K meshes), and the vertices keep the Offset from it (minimum 1.000 Offset measured);
    ///     MeshRobustRepair's simplification (SimplifyAlphaWrap) and quality pass keep the first part (they skip an operation
    ///     whose new triangles touch the input), their vertices stay at least about 0.35 Offset away (measured);
    ///   - the vertices lie on the offset surface (up to rounding; with the opt-in PullPinchPoints between Offset and 2 Offset
    ///     from the input), so between them the result can come closer
    ///     to the input than Offset (by the sagitta of the triangles); it stays within about Offset + Alpha (2 Offset + Alpha
    ///     with PullPinchPoints) where the facets come from carving. Where the manifold step moved cells inside it can reach farther (measured
    ///     up to 8.8 (Offset + Alpha) without RefineNonManifold, 1.1 with it, on an 800 mesh Thingi10K sample). These two
    ///     figures are measurements, not bounds (a soup of random triangles reached 1.45 with RefineNonManifold, #3494).
    ///   - What holds for every wrap: each point of a result triangle is within the radius R of the triangle's smallest
    ///     enclosing circle of one of its vertices, so within (distance of that vertex to the input) + R of the input.
    ///     ResultDistanceBound is the largest vertex distance plus the largest R of Result. Before Compute() nothing
    ///     bounds R in terms of Alpha and Offset.
    /// Alpha controls the detail: cavities and gaps narrower than about 2 * Alpha are not entered (they are
    /// wrapped over), and the result has triangles with a circumradius of at most about Alpha. Smaller Alpha =
    /// more detail, more triangles, more time (about 1 / Alpha^2). Offset keeps the result away from the input.
    /// Typical values: Alpha 1/100 to 1/20 of the bounding box diagonal, Offset 1/30 of Alpha.
    ///
    /// Triangle shape (derived here, not a claim of the paper; up to rounding and the contact margin, with Offset
    /// below Alpha / 2): every Steiner point is at least min(Offset, Alpha - Offset) from every other vertex (a rule 1
    /// point is the center of an empty ball larger than Alpha, unless a circumcenter on its dual edge is not finite and
    /// the edge is replaced by a long normal segment, see clamp_center; a rule 2 point lies that deep inside an empty
    /// circumsphere, see rule_projection). So a result triangle with a circumradius of at most Alpha has a min angle of
    /// at least asin(min(Offset, Alpha - Offset) / (2 Alpha)) = asin(Offset / (2 Alpha)) (0.95 degrees at the defaults, 2.9 degrees at Alpha = 10 Offset) and a max
    /// angle of at most 180 degrees minus twice that. Larger triangles, without an angle bound, come from the manifold
    /// step (outside cells moved inside, up to 179 degrees), from rejected Steiner points (Counts["rejected_points"]) and
    /// from PointLimitReached. RefineNonManifold refines at the spots where the manifold step would move cells first, which
    /// removes most of them (an 800 mesh Thingi10K sample at Alpha = 10 Offset: triangles below 0.5 degrees 28 -> 5, above
    /// 170 degrees 327 -> 40). Rule 2 points projected from the clamped dual edge (Counts["projection_fallbacks"], none
    /// measured) have no separation bound.
    ///
    /// Exception to the separation: on the retry after box corners on the result, a pinch point for an outside cell with a box corner (Counts["pinch_corner_points"], flat
    /// input: the huge cells above and below a plane of Steiner points) only lies strictly inside the cell's circumsphere, so
    /// it can be closer to a vertex than that and the triangles around it have no angle bound. The retry of Compute() after box
    /// corners on the result refines at non-manifold spots even with RefineNonManifold off.
    ///
    /// Not covered by the guarantees: with MaxSteinerPoints reached (PointLimitReached) the box corners can be
    /// vertices of the result.
    ///
    /// Supported input range (docs/internal/QA.md 2.5a): the largest coordinate magnitude lies in [2^-128, 2^128] (about 3e-39
    /// to 3e38), no coordinate is subnormal (below 2^-1022, about 2.2e-308), and the extent of the input is zero (a single point)
    /// or at least 2^-40 of the largest magnitude; otherwise Compute() returns false with InvalidInput. Measured (sphere, relative
    /// alpha 5, relative offset 100): usable between 2^-160 and 2^160; at 2^+-180 and 2^+-200 the wrap degrades or runs for minutes.
    ///
    /// Implemented from the paper, no code taken over (docs/SOURCES.md).
    /// </summary>
    public partial class MeshAlphaWrap
    {
        public enum WrapStatus
        {
            Success = 0,
            /// <summary> no triangles and no points </summary>
            EmptyInput = 1,
            /// <summary> non-finite coordinates, finite ones whose box (with its margin) does not fit doubles, or coordinates outside the supported range (class comment) </summary>
            InvalidInput = 2,
            /// <summary> Alpha / Offset not positive (eg relative values for an input of zero size) </summary>
            InvalidParameters = 3,
            Cancelled = 4,
            /// <summary>
            /// MaxSteinerPoints reached: the refinement stopped early. Result is set and has all the guarantees
            /// (closed, manifold, encloses the input), but has less detail than requested.
            /// </summary>
            PointLimitReached = 5,
            /// <summary>
            /// internal failure (should not happen), see Error; also if the result misses the guarantees (not closed,
            /// bowtie vertices; for a Success result also box corners on it or rejected rule 1 Steiner points): Result
            /// is then kept for diagnostics
            /// </summary>
            Failed = 6
        }

        /// <summary> (tests) force AlphaWrapOracle to take the #1730 ExactInterval / full-range fallback path </summary>
        internal bool ForceExactOracleForTests = false;

        /// <summary> (tests) disable the #2496 fast-entry band-bloat guard on AlphaWrapOracle </summary>
        internal bool DisableFastEntryBandGuardForTests = false;

        /// <summary> (tests) count fast-path queries and band fallbacks on the internal AlphaWrapOracle </summary>
        internal bool CountOracleStatsForTests = false;
        internal AlphaWrapOracle OracleForTests => oracle;

        /// <summary> input triangles (any mesh: soup, open, non-manifold); vertices without triangles are used as points </summary>
        public DMesh3 Mesh;
        /// <summary> additional input points (point cloud) </summary>
        public List<Vector3d> Points = new List<Vector3d>();

        /// <summary> ball radius (detail). If not positive: bounding box diagonal / RelativeAlpha </summary>
        public double Alpha = 0;
        public double RelativeAlpha = 20;
        /// <summary> distance of the result to the input. If not positive: bounding box diagonal / RelativeOffset </summary>
        public double Offset = 0;
        public double RelativeOffset = 600;

        /// <summary> stop refining after this many Steiner points (status PointLimitReached) </summary>
        public int MaxSteinerPoints = 2000000;
        /// <summary>
        /// Raw-size budget (0 or less = off, the default): if EstimatedTriangles, the size of the result estimated from the input before
        /// the refinement, is above this, Alpha and Offset are both scaled by sqrt(EstimatedTriangles / MaxEstimatedTriangles) (the size
        /// goes with 1 / Alpha^2; the ratio Offset / Alpha, and with it the angle bound of the class doc, stays), and AlphaCoarsening
        /// reports the factor (UsedAlpha and UsedOffset are the coarsened values). Unlike MaxSteinerPoints, which stops a refinement under
        /// way (PointLimitReached, the box corners can be on the result), the coarsened wrap is a complete wrap with all the guarantees, at
        /// the larger alpha: cavities and gaps up to about 2 * UsedAlpha are wrapped over. The wrap's time and its simplification's go with
        /// its size, not with the input's triangle count (issue #694: a closed sphere of 260 triangles flattened onto a plane gave 211,614
        /// triangles at diagonal / 300). The budget is on the estimate, not a bound on the result. Measured (EstimateDensity): the estimate
        /// is about twice the size of a closed solid and about the size of a closed surface of zero volume, so the result is about half the
        /// budget or the budget. An open input is wrapped on both sides of every sheet, so the area of its open components counts twice
        /// (a component is open if a chain of its boundary edges has a bounding box diagonal above 4 * alpha, see
        /// AlphaWrapEstimate): the result is about the budget there too, where it was twice the budget before. Vertices are welded
        /// by the cells of Alpha / 8, so corners that differ by rounding are one vertex, and a crack wider than a cell is an opening of its own. The area counts every input triangle, also
        /// duplicated faces, nested shells and interior walls that the wrap does not follow: their estimate is higher still, and the wrap
        /// coarser than the budget needs. Input points and segments have no area: an input of only points or segments is not coarsened.
        /// A budget far below the input's detail gives an alpha up to the size of the input (MaxEstimatedTriangles = 1: about the
        /// bounding box diagonal), a wrap of a few triangles around it; there is no lower bound.
        /// The estimate has an offset band (EstimatedRimTriangles, RimDensity, SharpDensity, SheetOffsetDensity): the rim of an open
        /// sheet or thin plate, the sharp edges of a solid and a sheet at a small Offset need triangles of the offset's size, which no density of
        /// Alpha has. Measured at the defaults: result / EstimatedTriangles 0.79 for an open curved sheet (7.8 before the band), 0.84 for a plate
        /// 1 x 1 x 1e-4 (4.0), 0.96 for two cubes with a gap of 1e-2 at relative alpha 5 (6.7), 0.82 at alpha / offset = 50 (4.8 at 25); closed
        /// solids 0.5 to 1.3. Alpha and Offset are coarsened together until the estimate with the band is the budget. A closed solid without sharp
        /// edges, at the size of its Alpha, has no band and the estimate it had. A part thin in two directions (a rod, a wire) counts as a plate
        /// (the estimate is then too high, a coarser wrap than needed, never too low); the thin test needs a consistently oriented surface.
        /// </summary>
        public int MaxEstimatedTriangles = 0;
        /// <summary>
        /// Correct the raw-size budget with the real count (false = off, the default; needs MaxEstimatedTriangles; design note
        /// docs/design/ALPHA_WRAP_BUDGET_CORRECTION.md, option D2, issues #2430). The input-side estimate overshoots the real raw size by 1.35
        /// to 6.85 times on the open inputs of the Thingi10K corpus, so a wrap that fits the budget is still coarsened. With this on, a wrap
        /// that MaxEstimatedTriangles coarsened is a pilot: from its real triangle count N1 and its coarsening k1 the factor of the budget is
        /// k2 = max(1, k1 * sqrt(N1 / MaxEstimatedTriangles)) (the count goes with 1 / alpha^2; 1 where the requested alpha is predicted within BudgetPassTolerance times the budget), and where k2 / k1 is below 0.9 the wrap runs
        /// again with alpha and offset coarsened by k2 (exactly the requested ones for k2 = 1: bit for bit the unbudgeted wrap). The second
        /// wrap is accepted only if it finishes with at most BudgetPassTolerance * MaxEstimatedTriangles triangles and without reaching its point
        /// stop (about 1.25 * BudgetPassTolerance * the budget, in Steiner points of the first wrap's density). If it is stopped or above that,
        /// one retry runs at the geometric mean sqrt(k1 * k2) of the pilot's and the predicted coarsening (the 1 / alpha^2 law underestimates the
        /// size over a coarsening above about 3), accepted by the same rule; if that is rejected too, the first wrap is computed again and kept
        /// (it is deterministic). AlphaCoarsening, UsedAlpha and UsedOffset are those of the accepted wrap. Counts: "budget_pass1_triangles";
        /// "budget_pass2" (1 the second pass was accepted; 0 it was not, and then read "budget_pass3": 1 the retry was accepted, 0 the first wrap
        /// is the result); "budget_pass2_stopped" (1 the second pass hit its point stop; set where it was not accepted); "budget_pass3_rejected"
        /// and "budget_pass3_stopped" (the retry ran and was rejected, and stopped by the point cap). The cost is up to the sum of the wraps'
        /// times: the pilot, the second pass and the retry (each about the budget, the second and third also limited by the point stop), and
        /// the pilot again if both are rejected: at most four wraps. BudgetPass1Coarsening is the pilot's factor.
        /// The law is exact for the bulk only (the rim terms go with 1 / alpha): a rim-heavy wrap may stay somewhat coarser than the budget needs.
        /// </summary>
        public bool TwoPassBudget = false;
        /// <summary> the largest raw triangle count of a second budget pass, as a multiple of MaxEstimatedTriangles (see TwoPassBudget) </summary>
        internal double BudgetPassTolerance = 1.3;
        double forcedCoarsening;
        /// <summary> with TwoPassBudget: the coarsening of the first (pilot) wrap, 0 if no pilot was read (the second pass does not run then, or the option is off) </summary>
        public double BudgetPass1Coarsening { get; private set; }
        /// <summary>
        /// Upper limit of the coarsening that MaxEstimatedTriangles applies (0 or less = no limit, the default; a value below 1 counts as 1,
        /// no coarsening): AlphaCoarsening is at most this, so alpha and offset are at most this many times the requested ones, and the
        /// result can be above the budget. Without it a small budget can multiply alpha by any factor, and the coarser wrap closes every
        /// cavity whose opening is narrower than about 2 * UsedAlpha: a hollow part behind a narrow neck is filled once alpha passes the
        /// neck (mesh 40118 of the 800 sample: coarsening 1.22 keeps the neck, 1.5 and above fill 34 % of the volume). Only with a budget.
        /// </summary>
        public double MaxAlphaCoarsening = 0;
        /// <summary>
        /// Density of the size estimate: EstimatedTriangles = EstimateDensity * (area of the input triangles, open components twice) / Alpha^2 + EstimatedRimTriangles. Measured (issue #694;
        /// relative alpha 50 to 200): closed solids (sphere, boxes, a plate of 1/100 thickness) 1.35 to 1.7 triangles per area / Alpha^2, so
        /// the estimate is about twice their size; a closed surface of zero volume (a sphere flattened onto a plane: the wrap covers both
        /// sheets, at the double density of zero thickness, see TraverseByEmptyBall) 3.0 to 3.3, about the estimate; an open sheet (a disc:
        /// the wrap covers its two sides, twice its area) 6.0 to 6.6, which EstimatedTriangles counts for open components (twice the area).
        /// </summary>
        public const double EstimateDensity = 3.0;
        /// <summary>
        /// Triangles per unit of rim length / Offset: the wrap goes around the boundary of an open sheet (and the rim of a thin
        /// plate) at the radius of the offset, with triangles of the offset's size. Measured on a curved sheet at alpha 0.012 to 0.12 and
        /// alpha / offset 4 to 50: 0.7 to 1.0 (the fit result = a / alpha^2 + b / alpha, b = 1.0 L / offset at ratio 50); 1.2 is above it.
        /// </summary>
        public static readonly double RimDensity = 1.2;
        /// <summary>
        /// Triangles per unit of sharp edge length / Offset of a closed solid (dihedral turn above 45 degrees): the empty ball touches a
        /// convex edge from outside. Measured: two cubes with a gap of 1e-2 at alpha 0.28 and offset 1.2e-3: 986 triangles, 12 of edge length, 0.14; cubes
        /// at smaller alpha (alpha / offset up to 50) show no rim term at all (result about 0.5 of the bulk estimate), so this only covers the first case.
        /// </summary>
        public static readonly double SharpDensity = 0.15;
        /// <summary>
        /// A sheet (open component, or half the area of a thin closed one) needs, beyond the bulk, SheetOffsetDensity * area / alpha^2 *
        /// (alpha / offset - SheetOffsetRatio) triangles: the wrap at the distance of the offset from a flat sheet follows it with triangles of
        /// about alpha * offset size. Measured on the curved sheet (area 1.04; 512 and 2048 triangles give the same): the sheet part of the
        /// result is (1.3 + 0.51 alpha / offset) * area / alpha^2 at alpha / offset 4 to 50, the bulk estimate (both sides) 6 area / alpha^2.
        /// </summary>
        public static readonly double SheetOffsetDensity = 0.6;
        /// <summary> see SheetOffsetDensity </summary>
        public static readonly double SheetOffsetRatio = 8.0;
        /// <summary> the ratio Alpha / Offset the estimate's offset band is computed with at most (a tiny offset would make the band infinite or, for an input with no sheet, 0 times infinite) </summary>
        public static readonly double MaxOffsetRatio = 1e6;
        /// <summary>
        /// Refine at the non-manifold spots of the carved surface before the manifold step (default true): the outside
        /// cells that the manifold step would move inside get a Steiner point on the offset surface, and the refinement
        /// continues (up to 10 rounds). The facets of moved cells were never gates (circumradius above Alpha, caps up to
        /// 179 degrees, the result up to several Offset + Alpha from the input); with the refinement most spots become
        /// manifold by carving, which keeps the bounds of the class doc there; the spots that remain are made manifold as
        /// before, without a bound. Costs about 20 % more time at Alpha = 10 Offset. The extra points count against
        /// MaxSteinerPoints: a wrap that reaches it here ends with PointLimitReached (the guarantees of that status), where
        /// it had Success without the refinement. A rule 1 point rejected during the refinement fails the result check as
        /// any other (Failed, then the retry with the other box).
        /// false: the manifold step alone, as before (the order of its candidates differs only where the old score rounded
        /// two volumes to the same value). Default on: owner decision 2026-11-02, with the time cost above.
        /// </summary>
        internal bool RefineNonManifold = true;
        const int MaxNonManifoldRounds = 10;

        /// <summary>
        /// Opt-in (default false): a third kind of Steiner point for the refinement at non-manifold spots (RefineNonManifold), for the
        /// outside cells for which neither point on the offset surface keeps the separation of the class doc. The projection of the
        /// cell's circumcenter onto the offset surface is moved back along the line to the circumcenter until it lies
        /// min(Offset, Alpha - Offset) inside the circumsphere. Such a point keeps the separation, but it is not on the offset surface:
        /// it is used only if it is at most 2 Offset from the input.
        /// With it, most spots become manifold by carving instead of being left to the manifold step. The manifold step put large
        /// facets on the result there, with no angle bound and far from the input: those were the result triangles below the angle
        /// bound (docs/internal/design/ALPHA_WRAP_MANIFOLD_QUALITY.md; 480 procedural wraps: 78 such triangles on 43 wraps, 0 on those with
        /// the option, +0.55 % triangles, about the same time). This is a measurement, not a bound: the remaining flips can still
        /// expose such facets (section 4 of the note: 1 triangle in one rotated frame, 0 there without the option).
        /// Counts["pinch_pulled_points"]: the pulled points inserted.
        /// <para>Relaxed promise: with this option the result vertices lie between Offset and 2 Offset from the input (up to
        /// rounding), not on the offset surface. All other guarantees of the class doc are the same: closed, manifold, the input
        /// strictly inside, the separation and the angle bound on triangles with a circumradius of at most Alpha. The facets the
        /// manifold step still moves have no bound, as without the option. Without RefineNonManifold (and outside the retry after
        /// box corners) it does nothing. Whether it becomes the default is an owner decision (800-run gate in the PR).</para>
        /// </summary>
        public bool PullPinchPoints = false;
        /// <summary> the band of PullPinchPoints: a pulled point at most this many offsets from the input </summary>
        internal const double PullMaxOffsets = 2.0;

        /// <summary>
        /// Refine result facets whose smallest angle is below this (degrees; 0 = off) before the manifold step: such a
        /// facet gets the center of its surface Delaunay ball as a Steiner point (where its dual Voronoi edge crosses the
        /// offset surface, as rule 1), otherwise the projection of its inside cell's circumcenter onto the offset surface
        /// (as rule 2), and the refinement continues, up to 10 rounds. This is the quality rule of Delaunay refinement on
        /// surfaces (Chew 1993; Boissonnat and Oudot 2005), with the separation of the class doc as the guard: a point is
        /// used only if it is at least min(Offset, Alpha - Offset) from every vertex (the center of an empty ball of that
        /// radius, or that deep inside an empty circumsphere), so the refinement terminates and the angle bound of the class
        /// doc holds. Facets that get no such point stay. It runs after RefineNonManifold, which then runs once more (the
        /// new points can make new pinches). Costs a few percent of triangles (docs/internal/design/ALPHA_WRAP_PAPER_NOTES.md
        /// section 7: the 1 %-worst angle 17.8 -> 20.4 degrees on Thingi10K meshes, with TraverseByEmptyBall). The extra
        /// points count against MaxSteinerPoints (PointLimitReached, as RefineNonManifold). 15 is a measured choice
        /// (section 7: 20 degrees gives more triangles, +6.8 %, and larger largest angles), not a derived bound (Chew's surface bound is 30 degrees); at 60 and
        /// above every facet counts as poor and the rounds run to their limit; NaN or a value &lt;= 0 turns it off.
        /// </summary>
        public double RefineMinAngleDegrees = 15;
        const int MaxQualityRounds = 10;

        /// <summary>
        /// Threads of the carving (0 = all cores, or one thread when Compute runs on a thread-pool thread, ie inside a caller
        /// that is parallel already; 1 = one thread). The result is the same for every value: the carving processes its queue in
        /// rounds of gates whose cells do not overlap, chosen and committed in a fixed order (docs/internal/design/ALPHA_WRAP_ROUNDS.md),
        /// so only the time depends on it. The same threads run the trial passes of the pinch refinement and the manifold step
        /// (the same result as one thread, bit for bit). They live for one Compute(); between parallel loops they spin for at
        /// most about a millisecond, then block.
        /// </summary>
        public int MaxThreads = 0;
        /// <summary> (tests) the threads the last main carving used (from MaxThreads) </summary>
        internal int UsedThreads { get; private set; }
        /// <summary>
        /// (tests) gates per round of the carving (Alpha Wrap 3.0 lever (B), docs/internal/design/ALPHA_WRAP_ROUNDS.md); 0 = one gate at
        /// a time: the order, and the result bit for bit, of the serial loop before the rounds
        /// </summary>
        internal int RoundWindow = 256;
        /// <summary> (tests) a round takes at most the queue's size divided by this (at least 1, at most RoundWindow) gates </summary>
        internal int RoundQueueDivisor = 64;

        /// <summary>
        /// Do not carve through a gap of the input that is narrower than the alpha ball (default true). The paper's test
        /// measures the ball against the vertices inserted so far, not against the input, so the carving can slip through a gap that no
        /// vertex marks yet into a space the ball does not reach: up to 2.4 times the triangles, switching with the last bit of Alpha or a
        /// translation of the input. With the guard a space where the center of the ball keeps Alpha from the input is entered only on a way that
        /// keeps Alpha too. A facet behind which no such way is found waits until no other is left (Counts["gates_postponed"]), and
        /// then gets a point of the offset surface instead (Counts["steiner_passage"]). Without such a facet the wrap is bit for bit that
        /// without the guard. An opening whose center line keeps more than Alpha + Offset is always entered; between Alpha and
        /// Alpha + Offset it depends on the vertices. The last step into a concave corner is carved as before. False gives the wraps of
        /// before bit for bit. No effect where Alpha is at most 2 * Offset.
        /// </summary>
        public bool GuardNarrowPassages = true;

        /// <summary>
        /// (tests) gates by the paper's Phi(f) (Definition 2: the smallest empty ball through the facet's vertices, along
        /// its dual Voronoi edge) instead of the facet's circumradius (false: the circumradius, as before). Phi(f) is at
        /// least the circumradius, so more facets are gates: the obtuse facets whose circumcircle is smaller than alpha
        /// but whose empty balls are not. It removes most result triangles above 150 degrees, and the quality refinement
        /// needs it (with the circumradius, its points leave such caps, up to 178 degrees). Costs triangles on thin sheets,
        /// as the paper's wrap does (a plate of thickness 0 at Alpha = diagonal / 300: twice the triangles, like CGAL's
        /// alpha wrap there; a plate of 1e-3: +24 %)
        /// </summary>
        internal bool TraverseByEmptyBall = true;

        /// <summary> make the result 2-manifold (otherwise it can have non-manifold edges and vertices, which DMesh3 rejects; for tests) </summary>
        internal bool MakeManifold = true;
        /// <summary> if the result misses the guarantees, wrap once more with a different box margin (off: for tests of the result check) </summary>
        internal bool RetryWithOtherBox = true;
        /// <summary> for tests: the first wrap with the box of the retry (different margins on each side), no retry </summary>
        internal bool StartWithOtherBox = false;
        /// <summary> for tests: rejects the insertion of a Steiner point of the given rule (1 or 2) when it returns true </summary>
        internal Func<int, bool> RejectInsertF;
        /// <summary> for tests: rule 2 always projects the clamped end of the dual edge (the fallback path) </summary>
        internal bool ForceProjectionFallback = false;
        bool asymmetricBox;
        // the retry after a result with box corners: the refinement at non-manifold spots runs even if RefineNonManifold is off
        // (without it the manifold step moves the cells with box corners inside, which is what failed)
        bool forceRefineNonManifold;

        /// <summary>
        /// Opt-in (default false; off, Compute() is the one before, bit for bit): snap the result back onto the input. After a
        /// successful wrap, every result vertex moves to its nearest point on the input triangles, as far as an exact check of its one ring
        /// allows: no degenerate triangle (the threshold of MeshRobustRepair.NotCleanReason), no flipped triangle, no self-intersection
        /// (exact). A refused move is tried at 1/2, 1/4 and 1/8 of the way, up to four rounds, in deterministic independent-set sub-rounds
        /// evaluated in parallel (MaxThreads), so the result does not depend on MaxThreads. The result stays closed, 2-manifold,
        /// consistently oriented and free of self-intersections (by induction over the checked moves) and keeps the wrap's topology.
        /// <para>What it gives up: the input is no longer strictly inside, the result no longer keeps the Offset from the input and it
        /// touches the input at every moved vertex (the guarantees of the class doc on the input, the offset band and the separation do
        /// not hold for the snapped result). The triangle shape is not kept either: at sharp convex edges of the input the wrap's rounding
        /// strip is flattened onto the edge, into slivers (measured on 66 procedural configurations, median: triangles with a smallest angle
        /// below 5 degrees 0.5 % -> 4.2 %, with a largest above 170 degrees 0.2 % -> 2.9 %, the smallest angle down to about 0); the angle
        /// bound of the class doc does not hold. SnapReport measures the result's angles.</para>
        /// <para>What it gains: the offset error leaves most of the surface (median 98 % of the vertices on the input; accuracy spikes: the
        /// median sample distance from 1e-3 to about 1e-9 of the diagonal at Alpha = diagonal / 100, Offset 1e-3). What it does not change:
        /// the worst point; concavities and gaps the ball did not enter stay bridged (the Alpha floor), and at sharp convex edges a share of
        /// the Offset remains. The replacement guarantee is SnapReport: a certified two-sided Hausdorff interval between the snapped result
        /// and the input triangles. Input points without triangles are not snap targets (an input of points only is not moved). The
        /// tetrahedra of ExtractTetMesh() are those of the wrap before the snap. The snap pass follows MaxThreads; the Hausdorff report runs
        /// MeshHausdorffDistance's own parallel loops whatever MaxThreads is (neither result depends on the threads). Guide:
        /// docs/guides/repair-and-wrapping.md.</para>
        /// </summary>
        public bool SnapToInput = false;

        /// <summary> the report of SnapToInput (null unless the snap ran in the last Compute()) </summary>
        public sealed class SnapToInputReport
        {
            /// <summary> vertices of the result; those that reached their nearest input point, moved part of the way, or stayed </summary>
            public int Vertices, MovedFully, MovedPartly, NotMoved;
            /// <summary> trial moves refused, by the first check that refused them (a vertex has up to four trials per round) </summary>
            public int RefusedDegenerate, RefusedFlip, RefusedIntersection;
            /// <summary>
            /// two-sided Hausdorff distance between the snapped result and the input triangles (MeshHausdorffDistance, Symmetric, with
            /// CertifiedUpper: the interval contains the exact distance, rounding included). HausdorffConverged: the interval is narrower
            /// than HausdorffTolerance; if not (the subdivision budget ran out: min(64 T, 2^19) subdivisions for T triangles of both meshes, a
            /// ceiling that bounds the report's time, so on large wraps the interval is not narrowed and HausdorffConverged is false),
            /// HausdorffUpper is still a certified upper bound, only looser; it can be double.MaxValue where a triangle's bound could not be
            /// resolved before the budget ran out (rounding in a degenerate triangle). NaN if the distance could not be computed (no input
            /// triangles). The report's parallel loops (MeshHausdorffDistance) do not follow MaxThreads; its result does not depend on the threads.
            /// </summary>
            public double HausdorffLower = double.NaN, HausdorffUpper = double.NaN;
            /// <summary> the tolerance of the Hausdorff interval (0.1 UsedOffset) </summary>
            public double HausdorffTolerance;
            public bool HausdorffConverged;
            /// <summary> the smallest and the largest angle of the result's triangles (degrees), measured, no bound </summary>
            public double MinAngleDegrees = double.NaN, MaxAngleDegrees = double.NaN;
            /// <summary> the shares of the result's triangles with a smallest angle below 5 degrees, and with a largest angle above 170 degrees </summary>
            public double ShareBelow5Degrees = double.NaN, ShareAbove170Degrees = double.NaN;
            /// <summary> MovedFully / Vertices (1 for a result without vertices) </summary>
            public double MovedFullyShare { get { return Vertices > 0 ? (double)MovedFully / Vertices : 1; } }
        }

        /// <summary> output of SnapToInput (null if it did not run) </summary>
        public SnapToInputReport SnapReport;

        /// <summary>
        /// Opt-in (default false; off, Compute() is the one before, bit for bit): make the result follow the input. After a successful wrap
        /// every vertex moves onto the input as with SnapToInput, and then the surface is refined where its triangles still lie away from it:
        /// edges are split and flipped so that inner corners and curves are followed instead of cut across. Every step is checked: it
        /// lowers the measured distance to the input, and the result stays closed, 2-manifold, consistently oriented and free of
        /// self-intersections (exact) and keeps the wrap's topology.
        /// <para>What it does not do: open what the wrap closed. A gap narrower than about 2 Alpha, and a hollow that is not reached from
        /// outside, stay closed; a smaller Alpha opens gaps.</para>
        /// <para>What it gives up is what SnapToInput gives up: the input is no longer strictly inside, and the distance and angle guarantees
        /// of the class doc do not hold. Do not use it where the wrap has to enclose the input.</para>
        /// <para>The result is compared with the plain wrap at the end, in both directions (FitReport). If its mean distance is larger, or its
        /// largest distance is larger by more than one Offset (the surface over a closed gap moves by up to that much with its rim), the plain
        /// wrap is returned, with FitReport.KeptPlainWrap set. Input points (Points) are not followed, and the ones off the triangles can end up outside; the comparison
        /// counts their distances too, so the plain wrap is returned where the fitted surface has left them.
        /// The tetrahedra of ExtractTetMesh() are those of the wrap before. Together with SnapToInput, SnapReport describes the final result.</para>
        /// </summary>
        public bool FitToInput = false;
        /// <summary> FitToInput refines where the surface is farther than this from the input. If not positive: half of UsedOffset. Smaller follows curves more closely, with more triangles and time </summary>
        public double FitTolerance = 0;

        /// <summary> the report of FitToInput: distances are measured at samples (of the wrap: vertices, edge midpoints and centroids; of the input: vertices, and points spread over its larger triangles), they are no bounds </summary>
        public sealed class FitToInputReport
        {
            /// <summary> the fitted surface was farther from the input than the plain wrap (see FitToInput), so the plain wrap is the result </summary>
            public bool KeptPlainWrap;
            /// <summary> the refinement stopped at its limit (5 times the wrap's triangles or 20 rounds) with places left above the tolerance </summary>
            public bool LimitReached;
            /// <summary> the tolerance used </summary>
            public double Tolerance;
            /// <summary> triangles of the plain wrap and of the fitted one </summary>
            public int WrapTriangles, FittedTriangles;
            /// <summary> edges split, vertices inserted in triangles, edges flipped </summary>
            public int Splits, Insertions, Flips;
            /// <summary> mean (by area) and largest distance from the surface to the input: plain wrap and fitted </summary>
            public double WrapMeanDistance, WrapMaxDistance, FittedMeanDistance, FittedMaxDistance;
            /// <summary> the same from the input to the surface </summary>
            public double InputToWrapMean, InputToWrapMax, InputToFittedMean, InputToFittedMax;
            /// <summary> the same from the input points (Points) to the surface (0 without points) </summary>
            public double PointsToWrapMean, PointsToWrapMax, PointsToFittedMean, PointsToFittedMax;

            // the rule of KeptPlainWrap (written so that a NaN is worse). One offset more is allowed for the largest distances: every vertex moves by about that much, so
            // a lid over a gap can move that far with its rim
            internal bool FittedIsWorse(double offset)
            {
                return !(FittedMeanDistance <= WrapMeanDistance && FittedMaxDistance <= WrapMaxDistance + offset
                    && InputToFittedMean <= InputToWrapMean && InputToFittedMax <= InputToWrapMax + offset
                    && PointsToFittedMean <= PointsToWrapMean && PointsToFittedMax <= PointsToWrapMax + offset);
            }
        }
        /// <summary> output of FitToInput (null if it did not run) </summary>
        public FitToInputReport FitReport;
        /// <summary> (tests) set up the fit pass before it runs; change the fitted mesh before it is compared with the plain wrap </summary>
        internal Action<AlphaWrapFitPass> ConfigureFit;
        internal Action<DMesh3> ChangeFittedForTests;

        /// <summary> (tests) set up the snap pass before it runs </summary>
        internal Action<AlphaWrapSnapPass> ConfigureSnap;
        /// <summary>
        /// the ceiling of the snap's Hausdorff report: SnapHausdorffBudget(T, this) subdivisions for T triangles of both meshes (tests lower it).
        /// Measured (net10.0, cloud container, CertifiedUpper): about 15 to 25 us per subdivision, so 2^19 take about 7 to 13 s; the report's own
        /// pass before the subdivisions (a distance query per vertex and a bound per triangle, in parallel) took 0.25 s for 191k triangles. The
        /// thin plate of 1e-4 of the diagonal at Alpha = diagonal / 100, Offset 1e-4 (191k triangles) needs 1.36M subdivisions to converge (31 s);
        /// with the ceiling it gives a certified upper bound of about ten offsets in 8.7 s (benchmarks/WrapAccuracyProbe README)
        /// </summary>
        internal int SnapHausdorffMaxSubdivisions = 1 << 19;

        /// <summary> the subdivision budget of the snap's Hausdorff report: min(64 T, ceiling) for T triangles of both meshes </summary>
        internal static int SnapHausdorffBudget(long triangles, int ceiling)
        {
            return (int)Math.Max(1, Math.Min(64 * Math.Max(0, triangles), Math.Max(1, ceiling)));
        }

        /// <summary> return true to cancel (checked during the refinement and the manifold step); null = never </summary>
        public Func<bool> CancelF = () => { return false; };

        bool cancelled() { return CancelF != null && CancelF(); }

        // outputs
        public DMesh3 Result;
        public WrapStatus Status;
        /// <summary> why Compute() failed, otherwise null </summary>
        public string Error;
        /// <summary> the alpha and offset used (absolute) </summary>
        public double UsedAlpha, UsedOffset;
        /// <summary>
        /// the estimated size of the result at the requested alpha, set by Compute() whether or not MaxEstimatedTriangles is on (since #1593 it
        /// does not depend on it); 0 before, and for an input Compute() rejects before the alpha is known. It is EstimateDensity * area of the input
        /// triangles, open components counted twice / alpha^2, plus EstimatedRimTriangles. The open components are looked for always, which costs
        /// time in proportion to the input's triangle count (benchmarks/OpenSoupWrapBenchmark). Input segments and points are not counted. An upper
        /// bound on the procedural sheets, plates and cubes of issue #1593 (result / estimate 0.5 to 1.3 on closed solids, 0.4 to 1.0 on those), see MaxEstimatedTriangles
        /// </summary>
        public double EstimatedTriangles;
        /// <summary>
        /// the part of EstimatedTriangles that is the offset band: the sheets close to the input and the rims and sharp edges, set
        /// by Compute() together with it; 0 for a closed solid without sharp edges and for a thick one at a small alpha / Offset
        /// </summary>
        public double EstimatedRimTriangles;
        /// <summary>
        /// the factor by which MaxEstimatedTriangles scaled alpha and offset (1: not coarsened).
        /// The factor can overflow to positive infinity even when UsedAlpha and UsedOffset are finite.
        /// </summary>
        public double AlphaCoarsening = 1;
        /// <summary> time per phase, for diagnostics </summary>
        public Dictionary<string, long> PhaseMilliseconds = new Dictionary<string, long>();
        /// <summary> Steiner points, carved cells etc, for diagnostics </summary>
        /// <summary>
        /// Number of Steiner points of the exception to the separation bound (class comment: pinch points for cells with a box corner on
        /// the retry); 0 for a result without it. Those points can have no min-angle bound around them
        /// </summary>
        public int CornerPinchPoints { get; private set; }
        /// <summary>
        /// An upper bound, up to rounding, on the distance from any point of Result to the input (the true largest distance can be
        /// smaller): the largest distance of a result vertex to the input plus the largest radius of the smallest circle enclosing a
        /// result triangle. NaN without a Result.
        /// Usual value: while all triangles are within Alpha, at most UsedOffset + UsedAlpha (2 UsedOffset + UsedAlpha with
        /// PullPinchPoints). A value clearly above that, say above 1.1 (UsedOffset + UsedAlpha), with PullPinchPoints 1.1
        /// (2 UsedOffset + UsedAlpha), means that the result has larger
        /// triangles (mostly from the step that makes it manifold, see the class comment) and may lie that far from the input. Then
        /// set PullPinchPoints, which leaves fewer spots to that step, or a smaller Alpha, which lowers the distance in absolute
        /// terms (relative to UsedOffset + UsedAlpha it can stay above 1.1), and read this value again. The value describes Result as
        /// Compute() left it: it is not updated if the caller changes that mesh.
        /// </summary>
        public double ResultDistanceBound { get; private set; } = double.NaN;
        public Dictionary<string, long> Counts = new Dictionary<string, long>();
        /// <summary> the triangulation of the last Compute() (for tests) </summary>
        internal Delaunay3 Triangulation { get { return dt; } }
        /// <summary> (tet meshing) true if cell c of Triangulation is inside the wrap after the last successful Compute() </summary>
        internal bool IsInsideCell(int c) { return label_of(c) == Inside; }

        public MeshAlphaWrap(DMesh3 mesh)
        {
            Mesh = mesh;
        }

        public MeshAlphaWrap(IEnumerable<Vector3d> points)
        {
            Points = new List<Vector3d>(points);
        }


        const byte Inside = 0, Outside = 1;
        // cells closer than ContactTolerance * Offset to the input count as intersecting it (margin for the
        // floating-point distances): the result keeps at least that distance
        const double ContactTolerance = 1e-6;

        AlphaWrapOracle oracle;
        internal TetInputStructures Shared;
        Delaunay3 dt;
        byte[] label = new byte[0];
        double alpha, offset, contact;
        /// <summary>
        /// A local alpha (default null = the uniform Alpha): the alpha at a point, absolute, in the input's units. The gate test of the carving
        /// (an alpha ball passes a facet if Phi(f) is larger than alpha) uses the value at the centroid of the facet, clamped to
        /// [AlphaFieldFloorOffsets * offset, alpha]: the field can only make the wrap finer than the (used) uniform alpha, never coarser, and
        /// not finer than 3 offsets, which keeps the Steiner separation of the class doc (min(offset, alpha - offset), with the floor value
        /// as alpha) and with it the termination. NaN counts as "no value here" (the uniform alpha). GuardNarrowPassages measures with the same value
        /// (each gate and each way with the alpha of its own facet, so where the field grows along the way of the ball, an earlier part of that way
        /// may keep only the smaller alpha). Nothing else of the wrap reads alpha, so
        /// the guarantees that do not depend on it stay as they are: the input is strictly inside (rules 1 and 2 decide on every carving, whatever the
        /// alpha), closed, consistently oriented, 2-manifold, no self-intersections. What changes is the detail: where the field is below the
        /// uniform alpha, cavities and gaps wider than about 2 * the local alpha are entered; the circumradius and angle bounds of the class doc
        /// hold with the local alpha (a facet whose radius is above the local alpha at its centroid is a gate). Where the field changes faster
        /// than the facets are large (a slope above about 0.5) a facet can be a gate for one of its neighbours and not for itself: the result is
        /// still a valid wrap, only less regular; MeshTetrahedralization grades its field with a slope of 0.25.
        /// The function is called from several threads (MaxThreads) and must be pure and thread-safe; for a deterministic result it must be a
        /// function of the point only. Not applied to the wrap's other passes (simplification, quality, feature pass): they take the uniform alpha.
        /// </summary>
        public Func<Vector3d, double> AlphaField;
        /// <summary> the smallest local alpha, in offsets (see AlphaField) </summary>
        public static readonly double AlphaFieldFloorOffsets = 3.0;
        double alpha_at(int c, int i)
        {
            if (AlphaField == null) return alpha;
            Index3i f = dt.FacetVertices(c, i);
            // (summed in the order of the vertex ids, so the two cells that share a facet get the same centroid to the last bit)
            int lo = Math.Min(f.a, Math.Min(f.b, f.c)), hi = Math.Max(f.a, Math.Max(f.b, f.c)), mid = f.a + f.b + f.c - lo - hi;
            Vector3d p = (dt.GetVertex(lo) + dt.GetVertex(mid) + dt.GetVertex(hi)) / 3.0;
            double a = AlphaField(p);
            return a < alpha ? Math.Min(alpha, Math.Max(a, AlphaFieldFloorOffsets * offset)) : alpha;
        }
        double diag;
        // distance of each triangulation vertex to the input (NaN = not computed)
        List<double> vertexDistance = new List<double>();
        GateQueue gates = new GateQueue();
        Stopwatch phaseTimer = new Stopwatch();

        // the parts of each refinement phase (wrap, wrap.pinches, wrap.quality, wrap.pinches2) as "<phase>/<part>": the
        // time in that phase only (the wrap.intersection / .touch / .insert keys are the totals over all of them)
        static readonly string[] splitParts = { "intersection", "touch", "insert", "carve", "trial" };
        readonly long[] splitLast = new long[5];
        long ticksCarve, ticksTrial;

        void split_phase(string name)
        {
            long[] now = { ticksIntersection, ticksTouch, ticksInsert, ticksCarve, ticksTrial };
            for (int k = 0; k < now.Length; ++k) {
                if (name != null) PhaseMilliseconds[name + "/" + splitParts[k]] = (now[k] - splitLast[k]) * 1000 / Stopwatch.Frequency;
                splitLast[k] = now[k];
            }
        }

        void end_phase(string name)
        {
            if (name == "wrap" || name == "wrap.pinches" || name == "wrap.quality" || name == "wrap.pinches2")
                split_phase(name);
            PhaseMilliseconds[name] = phaseTimer.ElapsedMilliseconds;
            phaseTimer.Restart();
        }

        /// <summary> computes Result; true on Success (see Status; Result is also set for PointLimitReached) </summary>
        public bool Compute()
        {
            // (the threads of the carving rounds and the trial passes, for this call)
            int threads = MaxThreads > 0 ? MaxThreads
                : System.Threading.Thread.CurrentThread.IsThreadPoolThread ? 1 : Environment.ProcessorCount;
            UsedThreads = threads;
            team = threads > 1 ? new WorkerTeam(threads) : null;
            ResultDistanceBound = double.NaN;
            // (CenterInput: the wrap runs on the input moved by the lattice multiple nearest to its bounding box centre, and its Result is moved back)
            DMesh3 meshWorld = Mesh; List<Vector3d> pointsWorld = Points; Func<Vector3d, double> fieldWorld = AlphaField;
            Vector3d shift = CenterInput ? plan_centering() : Vector3d.Zero;
            centerShift = shift;
            bool centered = shift.x != 0 || shift.y != 0 || shift.z != 0;
            try {
                if (centered) {
                    if (Mesh != null) {
                        var moved = new DMesh3(Mesh, false);
                        foreach (int v in moved.VertexIndices()) moved.SetVertex(v, moved.GetVertex(v) - shift);
                        Mesh = moved;
                    }
                    if (Points != null) {
                        var movedPoints = new List<Vector3d>(Points.Count);
                        foreach (Vector3d q in Points) movedPoints.Add(q - shift);
                        Points = movedPoints;
                    }
                    if (fieldWorld != null) { Vector3d sh = shift; AlphaField = (q) => fieldWorld(q + sh); }
                }
                SnapReport = null;
                FitReport = null;
                BudgetPass1Coarsening = 0;
                bool ok = compute_with_retry();
                if (ok && TwoPassBudget && MaxEstimatedTriangles > 0 && AlphaCoarsening > 1)
                    ok = budget_second_pass();
                bool snap = ok && (SnapToInput || FitToInput);
                // (here, in the frame of the oracle: before the result is moved back)
                if (Result != null && !snap)
                    ResultDistanceBound = distance_bound(Result, Vector3d.Zero);
                if (centered && Result != null)
                    foreach (int v in Result.VertexIndices()) Result.SetVertex(v, Result.GetVertex(v) + shift);
                Mesh = meshWorld; Points = pointsWorld; AlphaField = fieldWorld;
                if (snap) {
                    // (after the move back: a snapped or fitted surface lies on the input, and rounding it afterwards can push two parts of it through each other)
                    ok = snap_to_input();
                    if (Result != null)
                        ResultDistanceBound = distance_bound(Result, shift);
                }
                return ok;
            } finally {
                Mesh = meshWorld; Points = pointsWorld; AlphaField = fieldWorld;
                Shared = null;          // (a caller may keep this wrap for long, and the structures with it)
                team?.Dispose();
                team = null;
            }
        }

        // largest vertex distance to the input + largest radius of a triangle's smallest enclosing circle (ResultDistanceBound)
        // (shift: from the frame of m to that of the oracle)
        double distance_bound(DMesh3 m, Vector3d shift)
        {
            // (the vertices are on the offset surface up to rounding: IsCloserThan ends at the first primitive near enough, the
            // full search runs only for a vertex farther out, eg a pulled pinch point, a box corner or a snapped vertex)
            double farthest = UsedOffset * (1 + 1e-9);
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v) - shift;
                if (!oracle.IsCloserThan(p, farthest))
                    farthest = Math.Max(farthest, oracle.Distance(p));
            }
            double radius = 0;
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                radius = Math.Max(radius, EnclosingRadius(m.GetVertex(tv.a), m.GetVertex(tv.b), m.GetVertex(tv.c)));
            }
            return farthest + radius;
        }

        // radius of the smallest circle enclosing the triangle: half the longest edge, or the circumradius if it is acute
        internal static double EnclosingRadius(Vector3d a, Vector3d b, Vector3d c)
        {
            Vector3d ab = b - a, ac = c - a, bc = c - b;
            double x = bc.LengthSquared, y = ac.LengthSquared, z = ab.LengthSquared;
            double longest = Math.Max(x, Math.Max(y, z));
            if (2 * longest >= x + y + z)
                return 0.5 * Math.Sqrt(longest);
            return Math.Sqrt(x) * Math.Sqrt(y) * Math.Sqrt(z) / (2 * ab.Cross(ac).Length);
        }

        /// <summary>
        /// true (default): the wrap moves its input by the multiple of a power-of-two lattice (at least the bounding box diagonal) nearest to the
        /// centre of the input's bounding box before it computes, and moves Result back. The Steiner points are computed in doubles, so their
        /// rounding, and with it the near-tie decisions of the refinement, depend on the absolute coordinates: without centering a model at UTM
        /// coordinates gave another wrap than the same model near the origin (#2751: 86 of 118 Thingi models changed at an offset of 350000 m).
        /// With it, an input and its translate by a multiple of the lattice give the same result bit for bit in the centred frame; moved back to their own frames the results are identical up to one ulp at a few vertices (the move back rounds in each frame: 17 of 93 Thingi10K models, 1 to 3 vertices each, run 49926621328). The move is
        /// done only where the subtraction is exact for every coordinate and the input and the moved input are inside the supported range; otherwise, and for an input whose
        /// lattice multiple is 0 (the input is near the origin), nothing is moved and the result is that of before. Not used by the tetrahedral
        /// meshing (Triangulation is in the frame of the wrap). ExtractTetMesh moves its vertices back by rounding and returns null if that
        /// flips or flattens a tet (a near-flat sliver tet whose volume is within the rounding of the move back, seen for symmetric inputs of mm to cm size at UTM coordinates: set CenterInput false
        /// there). Result is moved back by rounding too, so its exact guarantees (see the class) hold for the centred frame, up to that rounding in the world frame. SnapToInput and FitToInput run after the move back, in the coordinates of the input, so their result is not rounded afterwards. Set false for the coordinates of before.
        /// </summary>
        public bool CenterInput = true;
        Vector3d centerShift = Vector3d.Zero;

        // the lattice multiple to move by (zero: do not move; see CenterInput)
        internal Vector3d plan_centering()
        {
            Vector3d lo = new Vector3d(double.MaxValue, double.MaxValue, double.MaxValue), hi = -lo;
            double biggest = 0;
            bool any = false;
            Func<Vector3d, bool> take = (q) => {
                for (int c = 0; c < 3; ++c) {
                    double a = Math.Abs(q[c]);
                    if (!MathUtil.IsFinite(q[c]) || (a != 0 && a < MinNormal)) return false;
                    biggest = Math.Max(biggest, a);
                    lo[c] = Math.Min(lo[c], q[c]); hi[c] = Math.Max(hi[c], q[c]);
                }
                any = true;
                return true;
            };
            if (Mesh != null)
                foreach (int v in Mesh.VertexIndices())
                    if (!take(Mesh.GetVertex(v))) return Vector3d.Zero;
            if (Points != null)
                foreach (Vector3d q in Points)
                    if (!take(q)) return Vector3d.Zero;
            if (!any) return Vector3d.Zero;
            // (an input outside the supported range is refused by setup() on its own coordinates, as before)
            if (biggest > 0 && (biggest < RangeMin || biggest > RangeMax)) return Vector3d.Zero;
            double extent = Math.Max(hi.x - lo.x, Math.Max(hi.y - lo.y, hi.z - lo.z));
            if (extent > 0 && extent < biggest * 9.094947017729282e-13) return Vector3d.Zero;
            double diagonal = (hi - lo).Length;
            if (!(diagonal > 0) || double.IsInfinity(diagonal)) return Vector3d.Zero;
            // (the smallest power of two that is at least the diagonal, from the exponent bits: Math.Log is not exact at powers of two)
            double lattice = PowerOfTwoAtLeast(diagonal);
            if (!(lattice >= diagonal)) return Vector3d.Zero;
            // (the lattice multiple nearest to the centre (lo + hi) / 2, ties up: lo + hi is taken as the exact sum s + e (TwoSum), so a translate by a lattice multiple, which can round
            // fl(lo + hi) differently at a half lattice, still rounds the same way)
            Vector3d shift = new Vector3d(LatticeShift(lo.x, hi.x, lattice), LatticeShift(lo.y, hi.y, lattice), LatticeShift(lo.z, hi.z, lattice));
            if (shift.x == 0 && shift.y == 0 && shift.z == 0) return Vector3d.Zero;
            if (!shift.IsFinite) return Vector3d.Zero;
            // (exact subtraction for every coordinate: TwoSum of v and -shift has no error; and no centered coordinate is subnormal)
            // (and the moved coordinates must pass the range rule of setup() too, outside_range; their extent is that of the input, and their largest magnitude is not above the input's)
            double mbiggest = 0;
            Func<Vector3d, bool> exact = (q) => {
                for (int c = 0; c < 3; ++c) {
                    double a = q[c], b = -shift[c], sum = a + b, bb = sum - a, err = (a - (sum - bb)) + (b - bb);
                    if (err != 0 || (sum != 0 && Math.Abs(sum) < MinNormal)) return false;
                    mbiggest = Math.Max(mbiggest, Math.Abs(sum));
                }
                return true;
            };
            if (Mesh != null)
                foreach (int v in Mesh.VertexIndices())
                    if (!exact(Mesh.GetVertex(v))) return Vector3d.Zero;
            if (Points != null)
                foreach (Vector3d q in Points)
                    if (!exact(q)) return Vector3d.Zero;
            if (mbiggest > 0 && (mbiggest < RangeMin || mbiggest > RangeMax)) return Vector3d.Zero;
            return shift;
        }

        // the multiple of the lattice nearest to (lo + hi) / 2 (exact tie: up); lattice is a power of two
        internal static double LatticeShift(double lo, double hi, double lattice)
        {
            double sum = lo + hi, bb = sum - lo, err = (lo - (sum - bb)) + (hi - bb);
            double x = sum / (2 * lattice), n = Math.Floor(x), f = x - n;
            bool up = f > 0.5 || (f == 0.5 && err >= 0);
            return (up ? n + 1 : n) * lattice;
        }

        // the smallest power of two that is at least x, exactly from the exponent bits; 0 if x is not a finite normal double or the result is out of [2^-900, 2^1000]
        internal static double PowerOfTwoAtLeast(double x)
        {
            if (!(x >= MinNormal) || double.IsInfinity(x)) return 0;
            long bits = BitConverter.DoubleToInt64Bits(x);
            int e = (int)((bits >> 52) & 0x7FF) - 1023;
            int k = (bits & 0xFFFFFFFFFFFFFL) == 0 ? e : e + 1;
            return k > 1000 || k < -900 ? 0 : BitConverter.Int64BitsToDouble((long)(k + 1023) << 52);
        }

        // TwoPassBudget: the first (coarsened) wrap is the pilot; see the option
        bool budget_second_pass()
        {
            BudgetPass1Coarsening = 0;
            double k1 = AlphaCoarsening, budget = MaxEstimatedTriangles;
            if (Status != WrapStatus.Success || Result == null || !(k1 > 1) || double.IsInfinity(k1))
                return true;
            long n1 = Result.TriangleCount, steiner1 = Counts.TryGetValue("steiner_points", out long sp) ? sp : 0;
            if (n1 <= 0)
                return true;
            double k2 = Math.Max(1.0, k1 * Math.Sqrt(n1 / budget));
            // (the law is approximate: where the requested alpha is predicted within the tolerance of the budget, it is tried, and accepted by the same tolerance)
            if (k1 * Math.Sqrt(n1 / (BudgetPassTolerance * budget)) <= 1.0)
                k2 = 1.0;
            Counts["budget_pass1_triangles"] = n1;
            BudgetPass1Coarsening = k1;
            if (!(k2 / k1 < 0.9))
                return true;
            // the point cap of the second pass: the budget's raw size times the first pass's points per triangle (a safety stop at 1.25 times the tolerance, so the acceptance test on the count, not the stop, decides near it)
            double capD = Math.Ceiling(1.25 * BudgetPassTolerance * budget * (double)steiner1 / n1);
            int savedMax = MaxSteinerPoints;
            int cap = capD >= savedMax ? savedMax : Math.Max(1, (int)capD);
            // the second pass at k2; where it is stopped or finishes above the tolerance, one retry at the geometric mean of k1 and k2 (the law
            // 1 / alpha^2 underestimates the size where gaps and slots open, which happens over a coarsening above about 3: #2430, run 50096355704)
            double k3 = Math.Sqrt(k1) * Math.Sqrt(k2);
            bool stopped = false, retryRejected = false, retryStopped = false;
            for (int attempt = 0; attempt < 2; ++attempt) {
                double k = attempt == 0 ? k2 : k3;
                bool okp;
                long np;
                try {
                    MaxSteinerPoints = cap;
                    forcedCoarsening = k;
                    okp = compute_with_retry();
                    np = Result != null ? Result.TriangleCount : 0;
                } finally {
                    MaxSteinerPoints = savedMax;
                    forcedCoarsening = 0;
                }
                if (Status == WrapStatus.Cancelled)
                    return false;
                bool stoppedNow = Status == WrapStatus.PointLimitReached;
                if (attempt == 0) stopped = stoppedNow; else retryStopped = stoppedNow;
                if (okp && Status == WrapStatus.Success && np <= BudgetPassTolerance * budget) {
                    Counts["budget_pass1_triangles"] = n1;
                    Counts["budget_pass2"] = attempt == 0 ? 1 : 0;
                    if (attempt == 0) {
                        Counts.Remove("budget_pass3");
                    } else {
                        Counts["budget_pass2_stopped"] = stopped ? 1 : 0;
                        Counts["budget_pass3"] = 1;
                    }
                    return true;
                }
                if (attempt == 1)
                    retryRejected = true;
            }
            // rejected: the first wrap again (deterministic; its internal state is what the callers of the wrap read)
            bool ok1 = compute_with_retry();
            Counts["budget_pass1_triangles"] = n1;
            Counts["budget_pass2"] = 0;
            Counts["budget_pass2_stopped"] = stopped ? 1 : 0;
            Counts["budget_pass3"] = 0;
            if (retryRejected) { Counts["budget_pass3_rejected"] = 1; Counts["budget_pass3_stopped"] = retryStopped ? 1 : 0; }
            return ok1;
        }

        bool compute_with_retry()
        {
            asymmetricBox = StartWithOtherBox;
            forceRefineNonManifold = false;
            bool ok = compute_once();
            // a result that misses the guarantees (box corners on it, from cells that stayed inside up to the box,
            // or a non-manifold remainder): once more with a slightly different margin on each side of the box. With
            // the same margin on all sides, symmetric inputs (eg a unit sphere, alpha = diagonal / 10) make nearly flat
            // cells of box corners and Steiner points; their Steiner points can be rejected, and the cells stay inside.
            if (Status == WrapStatus.Failed && Result != null && RetryWithOtherBox && !StartWithOtherBox) {
                asymmetricBox = true;
                forceRefineNonManifold = true;
                ok = compute_once();
                Counts["box_retries"] = 1;
            }
            return ok;
        }

        bool compute_once()
        {
            Result = null;
            Error = null;
            PhaseMilliseconds.Clear();
            Counts.Clear(); manifoldWork = 0;
            CornerPinchPoints = 0;
            phaseTimer.Restart();
            Status = setup();
            if (Status != WrapStatus.Success)
                return false;
            end_phase("setup");

            reset_refinement_counts();
            labelsManifold = false;
            skippedConfirm = false;
            changedSinceTrial = null;
            lastTrialVertices.Clear();
            localTrials = localFound = confirmTrials = confirmFound = 0;
            Status = refine_and_carve(RoundWindow > 0);
            end_phase("wrap");
            if (Status != WrapStatus.Success && Status != WrapStatus.PointLimitReached)
                return false;
            if (MakeManifold && (RefineNonManifold || forceRefineNonManifold) && Status == WrapStatus.Success) {
                // (the confirming full trial of this pass is left to the pass after the quality refinement, which runs then)
                skippedConfirm = false;
                Status = refine_non_manifold(!(SkipFirstConfirm && RefineMinAngleDegrees > 0));
                end_phase("wrap.pinches");
                if (Status != WrapStatus.Success && Status != WrapStatus.PointLimitReached)
                    return false;
            }
            // the quality refinement after the pinches: its points can make new pinches (they are many, and on the offset
            // surface near the spots the pinch refinement just resolved), so the pinch refinement runs once more after it
            // (on random soups the manifold step otherwise moved up to 4 times more cells, and the result reached 1.12
            // (offset + alpha) from the input)
            if (RefineMinAngleDegrees > 0 && Status == WrapStatus.Success) {
                Status = refine_quality();
                end_phase("wrap.quality");
                if (Status != WrapStatus.Success && Status != WrapStatus.PointLimitReached)
                    return false;
                if (MakeManifold && (RefineNonManifold || forceRefineNonManifold) && Status == WrapStatus.Success && (Counts["quality_points"] > 0 || skippedConfirm)) {
                    Status = refine_non_manifold();
                    end_phase("wrap.pinches2");
                    if (Status != WrapStatus.Success && Status != WrapStatus.PointLimitReached)
                        return false;
                }
            }

            // (the last trial run of the refinement at non-manifold spots found nothing to move and kept its labels: they
            // are what remove_pockets and make_manifold would give, see cells_moved_by_manifold_step)
            WrapStatus manifold = WrapStatus.Success;
            if (!(labelsManifold && MakeManifold)) {
                remove_pockets();
                manifold = MakeManifold ? make_manifold() : WrapStatus.Success;
            } else {
                Counts["manifold_reused"] = 1;
            }
            if (manifold != WrapStatus.Success) {
                Status = manifold;
                Error = manifold == WrapStatus.Cancelled ? null : "could not make the result manifold";
                return false;
            }
            end_phase("manifold");
            if (LocalPinchTrials) {
                Counts["local_trials"] = localTrials;
                Counts["local_trials_found"] = localFound;
                Counts["local_trials_confirmed"] = confirmTrials;
                Counts["local_trials_missed"] = confirmFound;
            }
            if (cancelled()) {
                Status = WrapStatus.Cancelled;
                return false;
            }
            Result = extract();
            end_phase("extract");
            if (Result == null) {
                Status = WrapStatus.Failed;
                return false;
            }
            Counts["result_triangles"] = Result.TriangleCount;
            CornerPinchPoints = Counts.TryGetValue("pinch_corner_points", out long cpp) ? (int)cpp : 0;
            Counts["result_box_corners"] = boxCornersInResult;
            // the guarantees, checked (topology only, cheap): a result that misses them is not reported as one that
            // has them (Result is kept for diagnostics)
            // (a rejected rule 1 point leaves a facet whose dual edge crosses the offset surface on the result: it can
            // come closer to the input than the offset, so the offset is not guaranteed)
            string violated = !Result.IsClosed() ? "not closed" : MeshIterators.BowtieVertices(Result).Any() ? "bowtie vertices"
                : (Status == WrapStatus.Success && boxCornersInResult > 0) ? "box corners on the result"
                : (Status == WrapStatus.Success && Counts["rejected_rule1"] > 0) ? "rule 1 Steiner points rejected (offset not guaranteed)" : null;
            if (violated != null) {
                Status = WrapStatus.Failed;
                Error = "result " + violated;
                return false;
            }
            return Status == WrapStatus.Success;
        }


        // SnapToInput: the angle quality of the snapped result (measured, no bound)
        static void snap_angles(DMesh3 m, SnapToInputReport report)
        {
            if (m.TriangleCount == 0)
                return;
            double lo = 180, hi = 0;
            int below = 0, above = 0;
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                var tri = new Triangle3d(m.GetVertex(tv.a), m.GetVertex(tv.b), m.GetVertex(tv.c));
                double a = AlphaWrapFeaturePass.MinAngle(tri), b = AlphaWrapFeaturePass.MaxAngle(tri);
                lo = Math.Min(lo, a); hi = Math.Max(hi, b);
                if (a < 5) below++;
                if (b > 170) above++;
            }
            report.MinAngleDegrees = lo; report.MaxAngleDegrees = hi;
            report.ShareBelow5Degrees = (double)below / m.TriangleCount;
            report.ShareAbove170Degrees = (double)above / m.TriangleCount;
        }

        // SnapToInput: the snap pass on Result, then the certified Hausdorff report (Status Cancelled and Result null if cancelled)
        bool snap_to_input()
        {
            phaseTimer.Restart();
            var report = new SnapToInputReport();
            DMesh3 snapped = new DMesh3(Result, true);
            // (a cancel seen once stays seen: CancelF need not latch, and a run whose Hausdorff report stopped on it must not read as Success)
            bool cancelSeen = false;
            Func<bool> cancel = () => cancelSeen || (cancelSeen = cancelled());
            DMeshAABBTree3 inputTree = FitToInput && Mesh != null && Mesh.TriangleCount > 0 ? new DMeshAABBTree3(Mesh, true) : null;
            var pass = new AlphaWrapSnapPass(snapped, Mesh) { CancelF = cancel, MaxThreads = MaxThreads, Team = team, Reach = 1.1 * UsedOffset };
            if (inputTree != null) pass.InputTree = inputTree;
            ConfigureSnap?.Invoke(pass);
            if (!pass.Compute() || cancelSeen) {
                Result = null;
                Status = WrapStatus.Cancelled;
                return false;
            }
            end_phase("snap");
            if (inputTree != null) {
                if (!fit_to_input(ref snapped, inputTree, cancel) || cancelSeen) {
                    Result = null;
                    FitReport = null;
                    Status = WrapStatus.Cancelled;
                    return false;
                }
                end_phase("fit");
            }
            if (!SnapToInput) {
                Result = snapped;
                return true;
            }
            report.Vertices = pass.Vertices; report.MovedFully = pass.MovedFully; report.MovedPartly = pass.MovedPartly; report.NotMoved = pass.NotMoved;
            report.RefusedDegenerate = pass.RefusedDegenerate; report.RefusedFlip = pass.RefusedFlip;
            report.RefusedIntersection = pass.RefusedIntersection;
            snap_angles(snapped, report);
            report.HausdorffTolerance = 0.1 * UsedOffset;
            if (Mesh != null && Mesh.TriangleCount > 0 && snapped.TriangleCount > 0) {
                int budget = SnapHausdorffBudget((long)snapped.TriangleCount + Mesh.TriangleCount, SnapHausdorffMaxSubdivisions);
                var hd = new MeshHausdorffDistance(snapped, Mesh) {
                    Symmetric = true, CertifiedUpper = true, Tolerance = report.HausdorffTolerance,
                    MaxSubdivisions = budget, CancelF = cancel };
                bool computed = hd.Compute();
                if (cancelSeen) {
                    Result = null;
                    Status = WrapStatus.Cancelled;
                    return false;
                }
                if (computed) {
                    report.HausdorffLower = hd.LowerBound;
                    report.HausdorffUpper = hd.UpperBound;
                    report.HausdorffConverged = hd.Converged;
                }
            }
            end_phase("snap.hausdorff");
            Counts["snap_moved_fully"] = report.MovedFully;
            Result = snapped;
            SnapReport = report;
            return true;
        }

        // mean and largest distance of the input points to a surface
        void points_distance(DMeshAABBTree3 tree, double reach, out double mean, out double max)
        {
            var d = new double[Points.Count];
            const int Chunk = 4096;
            for (int off = 0; off < d.Length; off += Chunk) {
                int start = off;
                AlphaWrapVertexRounds.Run(team, Math.Min(Chunk, d.Length - off), i => {
                    Vector3d p = Points[start + i];
                    d[start + i] = Math.Sqrt(MeshQueries.TriDistanceSqr(tree.Mesh, AlphaWrapFitPass.NearestTriangle(tree, p, reach), p));
                });
            }
            double sum = 0; max = 0;
            foreach (double x in d) { sum += x; if (!(x <= max)) max = x; }
            mean = sum / d.Length;
        }

        // FitToInput: refines the snapped wrap; the plain wrap in its place if that is nearer to the input
        bool fit_to_input(ref DMesh3 mesh, DMeshAABBTree3 inputTree, Func<bool> cancel)
        {
            DMesh3 plain = Result;
            var report = new FitToInputReport { Tolerance = FitTolerance > 0 ? FitTolerance : 0.5 * UsedOffset, WrapTriangles = plain.TriangleCount };
            var fit = new AlphaWrapFitPass(mesh, Mesh) { Tolerance = report.Tolerance, MinEdgeLength = report.Tolerance, CancelF = cancel,
                MaxThreads = MaxThreads, Team = team, InputTree = inputTree };
            ConfigureFit?.Invoke(fit);
            if (!fit.Compute()) return false;
            ChangeFittedForTests?.Invoke(mesh);
            report.Splits = fit.Splits; report.Insertions = fit.Pokes; report.Flips = fit.Flips; report.LimitReached = fit.LimitReached;
            report.FittedTriangles = mesh.TriangleCount;
            double reach = 1.1 * UsedOffset;    // (most of the plain wrap is one offset away)
            var plainTree = new DMeshAABBTree3(plain, true);
            var fittedTree = new DMeshAABBTree3(mesh, true);
            // (the plain wrap at the same kind of samples as the pass measures the fitted one: with fewer of them it would look nearer than it is)
            if (!AlphaWrapFitPass.Distances(plain, inputTree, MaxThreads, team, cancel, out report.WrapMeanDistance, out report.WrapMaxDistance, reach: reach)
                || !AlphaWrapFitPass.Distances(mesh, inputTree, MaxThreads, team, cancel, out _, out double vertexMax, true, reach: report.Tolerance)
                || !AlphaWrapFitPass.Distances(Mesh, plainTree, MaxThreads, team, cancel, out report.InputToWrapMean, out report.InputToWrapMax, cells: plain.TriangleCount, reach: reach)
                || !AlphaWrapFitPass.Distances(Mesh, fittedTree, MaxThreads, team, cancel, out report.InputToFittedMean, out report.InputToFittedMax, cells: plain.TriangleCount, reach: report.Tolerance))
                return false;
            // (the pass keeps the distances at the edge midpoints and centroids; only the vertices are missing)
            report.FittedMeanDistance = fit.MeanAfter;
            report.FittedMaxDistance = vertexMax <= fit.MaxAfter ? fit.MaxAfter : vertexMax;
            if (Points != null && Points.Count > 0) {
                if (cancel()) return false;
                points_distance(plainTree, reach, out report.PointsToWrapMean, out report.PointsToWrapMax);
                if (cancel()) return false;
                points_distance(fittedTree, report.Tolerance, out report.PointsToFittedMean, out report.PointsToFittedMax);
            }
            report.KeptPlainWrap = report.FittedIsWorse(UsedOffset);
            if (report.KeptPlainWrap)
                mesh = new DMesh3(plain, true);
            FitReport = report;
            return true;
        }

        const double RangeMin = 2.9387358770557188e-39, RangeMax = 3.402823669209385e38;   // 2^-128, 2^128

        /// <summary> null if no coordinate is subnormal, the largest coordinate magnitude is zero or in [2^-128, 2^128], and the extent is zero or at least 2^-40 of the largest one, otherwise why not </summary>
        static string outside_range(List<Vector3d> tris, List<Vector3d> pts)
        {
            Vector3d lo = new Vector3d(double.MaxValue, double.MaxValue, double.MaxValue), hi = -lo;
            double biggest = 0;
            foreach (var list in new[] { tris, pts })
                foreach (Vector3d p in list)
                    for (int c = 0; c < 3; ++c) {
                        double a = Math.Abs(p[c]);
                        if (a != 0 && a < MinNormal)
                            return "outside the supported range: a coordinate is subnormal (below 2^-1022)";
                        biggest = Math.Max(biggest, a);
                        lo[c] = Math.Min(lo[c], p[c]);
                        hi[c] = Math.Max(hi[c], p[c]);
                    }
            if (biggest > 0 && (biggest < RangeMin || biggest > RangeMax))
                return "outside the supported range: the largest coordinate magnitude is outside [2^-128, 2^128]";
            double extent = Math.Max(hi.x - lo.x, Math.Max(hi.y - lo.y, hi.z - lo.z));
            if (extent > 0 && extent < biggest * 9.094947017729282e-13)
                return "outside the supported range: the extent of the input is below 2^-40 of the largest coordinate magnitude";
            return null;
        }
    }
}
