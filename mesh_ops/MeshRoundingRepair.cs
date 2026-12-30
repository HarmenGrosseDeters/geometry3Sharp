// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;

// MeshRoundingRepair: this file holds the settings, results, Apply() and the passes. The other parts start with what they hold; the main ones:
//   MeshRoundingRepair.SpatialIndex.cs: tolerances per component, positions, intersection tests and the tree of nearby triangles
//   MeshRoundingRepair.Partners.cs: hub vertices, partner lists of intersecting triangles and the edit's work lists
//   MeshRoundingRepair.Effort.cs: the effort budget and the drift bound
//   MeshRoundingRepair.Evaluation.cs: judging an edit (pair tests, witnesses, improves) and committing it
//   MeshRoundingRepair.Edits.cs: the edits (collapse, flip, zip, strips, separating, removing, sliding and moving vertices)
//   MeshRoundingRepair.Searches.cs: joint moves, the position search and the conflict stage
namespace g3
{
    /// <summary>
    /// Repairs what rounding exact vertex coordinates to double leaves behind (eg the output of
    /// ExactMeshBoolean, whose intersection points are rational): self-intersections, and degenerate
    /// triangles (needles and caps where intersection points nearly coincide), by local edits whose result
    /// is checked with exact predicates on the doubles. Only edits that create neither a new intersection nor
    /// a new degenerate triangle in their neighbourhood and remove at least one are applied, so the counts
    /// never grow and the repair terminates.
    ///
    /// The edits follow the modification stage of Milenkovic and Sacks ("Geometric rounding and feature
    /// separation in meshes", CAD 2019), applied after rounding: contract a short edge (length at most
    /// MaxDisplacement times the diagonal; the kept vertex at one of the two ends, which keeps the
    /// coordinates as they are, or at the midpoint), flip an edge (caps), and, beyond the paper, move a single
    /// vertex by a small amount, within MaxDisplacement (along the normal of the triangle it intersects or away from the base of a
    /// cap), which separates intersections that no contraction can (sheets that come within a rounding unit
    /// of each other), and zip two caps on both sides of an edge whose apexes lie on it (a flip would give two
    /// caps again: both are removed and the neighbouring edges along the segment split at the apexes), and,
    /// generalizing the zip, zip a strip: degenerate triangles and slivers connected across edges along a line (eg
    /// fans of nearly collinear points in degenerate input, where every flip gives slivers again), a disk whose
    /// boundary runs strictly monotone along the segment between its two farthest boundary vertices on both sides and
    /// all of whose vertices, the inner ones too, lie between them along it, is removed, and the triangles outside it
    /// along both sides (distinct, their third corners outside the strip) are split at the vertices of the other side,
    /// so that both share one chain (StripZips). Where the coordinates are coarse (far from the origin compared to the
    /// mesh's size, see UlpFactor), a vertex of valence 3 that the rounding put onto the position of another vertex is
    /// removed, its three triangles replaced by the one of its neighbours (VertexRemovals; also, at any coordinates, a corner of valence 3 of
    /// a degenerate triangle that nothing else repaired, #2979), and FixedVertexF is not used if
    /// FixedWhereCoarse is false (the fixed vertices carry rounding errors of the size of the bound there themselves). The
    /// contractions keep the mesh manifold (link condition, DMesh3.CollapseEdge). Edits at the boundary of open
    /// meshes stay on the boundary curve: a boundary vertex keeps its coordinates in a contraction and is
    /// removed only by contracting a boundary edge into its other end (an interior edge between two boundary
    /// vertices, which would pinch the mesh, is not contracted; an interior vertex may be contracted into a
    /// boundary vertex), and it moves only along one of its boundary edges of the input whose other end has not
    /// moved (not past that end, and over several moves towards the same end); flips and zips do not change
    /// boundary edges. So the boundary keeps its loops, every boundary vertex left stays where it was or on the
    /// input curve, and the curve moves by at most the length of a contracted edge or a move. Bowtie vertices on
    /// the boundary are not edited. No triangle may turn over in an edit (a fold, which is not an intersection),
    /// except slivers
    /// (below 100 times the degenerate area) and triangles not higher than twice the distance a vertex moves
    /// (a move cannot turn over a triangle higher than the move, so the rule matters for flips and zips: tiny
    /// triangles may turn over, they are only checked for intersections and degeneracy). Closed components that keep a
    /// degenerate triangle or were edited, and are tiny (below 1e4 times the degenerate area, eg a flat tetrahedron
    /// between intersection points that nearly coincide) or thinner than MaxDisplacement times the diagonal
    /// (eg the slivers that are the difference of two nearly coincident solids), are removed if
    /// RemoveTinyComponents, as Milenkovic and Sacks do, but (#1216, owner 2026-11-22) only where the coordinates do not
    /// resolve them or the repair could not leave them as they were: a component that before the edits was thinner than 4
    /// units in the last place of its largest coordinate (exact, for the computed area), one that keeps a defect (a
    /// degenerate triangle, an intersecting pair, a contact the rounding made), one whose volume the edits changed by more
    /// than a factor 2 or turned over (exact), and one that was not measured before the edits (neither tiny nor thin then,
    /// within a factor 2). A thin solid that the edits left as it was stays (docs/research/ROUNDING_THIN_SOLIDS_2026-11.md:
    /// before, one contraction of 1e-10 anywhere in a sheet removed the sheet). Every removed component is listed
    /// (RemovedComponentInfos: triangles, area, volume, thickness, reason). A removed component that was at least 256 units
    /// in the last place and 1e-3 of the bound thick before the edits and went for one of the other reasons (or, edited, for a
    /// numerically zero volume after the edits) is a solid of
    /// the exact result that matters at the scale of the mesh (RemovedResolvable), and the repair is not clean; thinner
    /// removals leave it clean. Nothing is removed
    /// if the rule before #1216 would leave nothing of a mesh whose input is itself
    /// thin or tiny: KeepWhenEmptied, set by ExactMeshBoolean, #985. Open components are kept (they may close the rest of the
    /// mesh by position), so an isolated sliver that no edit can repair is left and counted in RemainingDegenerate.
    ///
    /// The degenerate test is the one of MeshRobustRepair.NotCleanReason (area below DegenerateArea times the
    /// squared diagonal, or exactly collinear corners); intersections are those of
    /// MeshRepairMetrics.SelfIntersections (exact, also between neighbours that overlap). With
    /// SharedPositionsTouch, vertices at the same position count as shared, so that sheets which touch at
    /// duplicated vertices (ExactMeshBoolean splits where solids touch) do not count as intersecting there; then
    /// no edit moves a vertex onto a position where other vertices are (which would make a new, uncounted
    /// contact), and a contraction keeps the contact points as they are (the kept vertex at its own position). Where the
    /// caller knows the exact point of each vertex (ExactMeshBoolean), vertices of different exact points that the
    /// rounding put at one position are not a contact of the solid but a defect: after the passes, the vertices of the
    /// other points are moved off the position, one at a time (towards its neighbours or along its normal, a few units in
    /// the last place first), checked like every edit, so that they then meet the other sheet nowhere; the point with the
    /// most vertices there stays, and a point with several vertices there is not moved apart, so a contact of one exact
    /// point is kept (InitialFalseContacts, RemainingFalseContacts; IsClean requires none left).
    /// What the passes leave (a degenerate triangle or an intersecting pair that no edit above repairs) is searched for a
    /// vertex position that does: one corner of the defect (of an intersecting pair: of its first triangle; corners kept
    /// by FixedVertexF last, no boundary vertex and no bowtie) is moved along one of the 26 directions with components
    /// -1, 0, 1 by its room over 2^j, j = 7 down to 0 (the smallest size first; the room: the bound minus the largest
    /// bound of the triangles and ghosts at the vertex), to the first position that is accepted like every edit: within the bound,
    /// no new intersection or degenerate triangle, one defect fewer. Then the passes run again, and the search, until it
    /// accepts nothing (PositionSearchMoves; docs/internal/design/SAFE_ROUNDING.md section 9). Not with MaxPasses 0. Its
    /// candidates are evaluated within the effort limits like the edits of the passes, so on a result with many defects
    /// that no position repairs the search can be what reaches the limit (EvaluationLimitReached).
    /// The last resort, after everything else (the removal of tiny components included) and only for a degenerate triangle that is
    /// still left (JointSearch, JointMoves; docs/research/ROUNDING_DEGENERATE_LEFT_2026-11.md): two of its free corners move together,
    /// each by its room over 2^j (the same j, the smallest first) along one of the 26 directions, in the order of their positions. A
    /// triangle with an edge of 1e-10 cannot be lifted above the degenerate area by one corner within the bound, by two it can. The pair
    /// is one edit for improves (the triangles of both are removed and added again; no defect more, fewer in all, the orientation rule
    /// of every edit with the displacement of each triangle's own moved corners) and for the drift (the bound of the triangles and ghosts at both, at their new positions; each vertex moves by at most its
    /// room, so the bound holds). A result that has no degenerate triangle without it is the same with it, bit for bit. The stage has its
    /// own evaluation budget (JointStageEvaluationsPerDefect) and never sets EvaluationLimitReached; it skips a closed component that is
    /// inside out (a cavity is not). Where the rounds of the free pairs make no move and a degenerate triangle is left, the extension of the stage (JointExtension,
    /// JointMovesWithFixedCorner; docs/internal/design/SAFE_ROUNDING.md section 9.1.1) goes on: the pairs that include a corner that FixedVertexF marks
    /// (a preference; never one that FixedHard keeps), then the free pairs with two levels j that differ (by at most 3), each round with
    /// a budget of its own; a corner that FixedVertexF marks can be moved by it, within the bound like every other. The work of its searches
    /// that make no move is capped for the stage (JointExtensionWastedProposals, JointExtensionWastedProbes: about 32 triangles it cannot repair).
    /// The same for a crossing, or a contact the rounding made, that is still left (ConflictSearch, ConflictMoves; docs/internal/design/SAFE_ROUNDING.md
    /// section 9.2): on a thin sheet every single move that removes it makes a crossing with the next triangle, so the vertex moves together
    /// with a corner of that crossing, as one edit of the same rule. What even that leaves, degenerate triangles included, is tried with up to
    /// eight vertices around the defect moved at once (MeshRoundingRepairJointSample.cs, JointSampleRepairs; section 9.5).
    ///
    /// Where defects are left even then, the drift around them is measured (MeshRoundingRepairMeasuredDrift.cs, measured_stage): the carried bounds
    /// add up displacements, and a vertex that slid along a flat crease has used up its bound although the surface has not moved. The distance
    /// between the surface and the one at the start, both ways, replaces them, and the passes and searches run again within the same bound (not the
    /// conflict search, which has run before). A result without a defect before is the same with it, bit for bit.
    ///
    /// Usage: construct with the mesh (modified in place), optionally set FixedVertexF to the vertices whose
    /// position should be kept where possible (eg input vertices), call Apply(). Apply() returns IsClean:
    /// RemainingDegenerate is counted again at the end, RemainingIntersections too if there were any (no
    /// edit adds one: each is checked exactly against all triangles near it), so a clean result is free of
    /// self-intersections and degenerate triangles (Milenkovic and Sacks get the same guarantee by separating
    /// the features before rounding; this works on the rounded mesh and has no guarantee that every case can
    /// be repaired).
    ///
    /// Bounded displacement (the reference rule, docs/internal/design/SAFE_ROUNDING_D1_DRIFT.md): every triangle has three anchors,
    /// where its corners were when its bound was last certified, and a carried bound c; at the start the anchors are its
    /// corners and c = 0. Its bound is c plus the largest distance of a corner from its anchor. A triangle that a
    /// contraction collapses becomes a ghost with the same record, on the vertex or edge it collapsed onto (the ghosts of
    /// the vanishing vertex go to the kept one). Every edit has a bound on how far it moves the surface: the distance a
    /// vertex moves (moves, slides, contractions: the kept vertex's new position from both ends), for a flip the
    /// smallest of twice the distance between the flipped edge and the new one, a bound from the distances of the
    /// corners to the other side's triangles (each bounded by the distance to the nearest edge), and 0 for a convex
    /// quad in one plane (exact), for a
    /// zip twice the distance of the apexes to the edge, for a vertex removal the distance of the vertex to the new
    /// triangle (with the vertex moved to its nearest point there, its three triangles tile the new one), for a strip zip twice the largest distance of the strip's
    /// vertices to the line through its ends (with them moved onto it, in their order along it, the old and the new
    /// triangles cover the same set). A move or a contraction changes no anchor: its drift is the largest bound, at the
    /// new positions, of the triangles and ghosts at the moved and the vanishing vertex. Any other edit has the drift
    /// N = the largest bound of the triangles it removes and of the ghosts it loses (on a vertex or edge that is gone
    /// after it), plus its own bound; its added triangles get their corners as anchors and c = N. An edit whose drift
    /// would exceed maxLength (MaxDisplacement times the diagonal, or the ulp or the absolute term, see UlpFactor) is not
    /// applied. By induction over the edits, every point of the anchors' triangle of a triangle lies within its c of the
    /// surface at the start, and every point of that surface within c of the anchors' triangle of some triangle or ghost;
    /// a point of a triangle (or of a ghost's vertex or edge) is within the largest distance of a corner from its anchor
    /// of the point with the same barycentric coordinates there. Each edit other than a move or a contraction moves every
    /// point of the triangles it removes to within its bound of the triangles it adds, and back. Edits stay within one
    /// connected component. So the Hausdorff distance between the
    /// repaired surface and the surface at the start (the rounded mesh), both without the components removed as tiny
    /// or thin, is at most MaxDrift &lt;= maxLength, up to the rounding of the distance computations: an absolute
    /// error of a few units in the last place of the largest coordinate per edit, negligible against maxLength unless
    /// the mesh lies far from the origin compared to its size. The volume of a closed solid changes in a move or a
    /// contraction by at most the edit's bound times the area of the triangles it removes (the change is a third of
    /// the move times the area vector of the link); flips and zips change it by the volume between the old and the
    /// new triangles (a tetrahedron for a flip), measured at most a third of the same product (strip zips at most 0.18 of it, over 9039 strip
    /// zips of poked-sphere clusters with w >= 1e-13, at most 0.07 with the offsets in the surface). Removed components
    /// add their volume (thin ones: below maxLength times half their area; tiny ones: area below 1e4 times the
    /// degenerate area).
    /// Cost: one global exact self-intersection check (two or more if there are intersections), plus local
    /// work per defect.
    /// Supported input range (docs/internal/QA.md 2.5a): the largest coordinate magnitude of the triangles is in [2^-200, 2^200] (about 6e-61 to
    /// 2e60) and no coordinate is subnormal. A single coordinate far smaller than the largest (a result coordinate that cancels toward 0) is in range.
    /// Components far apart in size are not a range matter (remove_tiny_components, ScaleDisparity). ExactMeshBoolean judges its result, not its inputs.
    /// Outside, Apply() returns false with OutsideRange and the mesh is not touched.
    /// Implemented from the paper, no code taken over (docs/SOURCES.md).
    /// </summary>
    public partial class MeshRoundingRepair
    {
        /// <summary> the mesh, repaired in place </summary>
        public DMesh3 Mesh;
        /// <summary>
        /// a triangle is degenerate below this area, relative to the squared diagonal of the box of all triangles, as
        /// MeshRobustRepair.NotCleanReason, unless the components lie far apart (that diagonal above 100 times the largest
        /// connected component's): then relative to the largest component's diagonal (a part far from the rest would
        /// make every triangle of the rest degenerate), and NotCleanReason may still call the result degenerate
        /// </summary>
        public double DegenerateArea = 1e-12;
        /// <summary>
        /// above 0: DegenerateArea is relative to this diagonal instead of that of the mesh as it is when Apply starts (the mesh is a part of something larger, and is judged as that)
        /// </summary>
        internal double DegenerateAreaDiagonal = 0;
        // DegenerateArea with that in it, for the diagonals of component_scales; set at the start of apply
        double relativeDegenerateArea = 1e-12;
        double relative_degenerate_area()
        {
            double diagonal = DegenerateAreaDiagonal > 0 ? triangle_bounds().DiagonalLength : 0;
            if (!(diagonal > 0))
                return DegenerateArea;
            double sizes = DegenerateAreaDiagonal / diagonal;
            return DegenerateArea * (sizes * sizes);
        }
        /// <summary>
        /// longest edge contracted and farthest vertex move, relative to the diagonal of the largest connected component
        /// (see DegenerateArea); also the bound on how far the surface moves in all edits together (see the class comment,
        /// MaxDrift)
        /// </summary>
        public double MaxDisplacement = 1e-5;
        /// <summary> vertices at the same position count as shared vertices (touching sheets, see class comment) </summary>
        public bool SharedPositionsTouch = false;
        /// <summary> vertices whose position is kept where possible (tried last as the moved vertex; a strip zip removes the inner vertices of its strip, fixed or not); null = none </summary>
        public Func<int, bool> FixedVertexF = null;
        /// <summary>
        /// the positions a vertex may be moved to, as a hard constraint (vertex, new position): a move or a contraction that puts the vertex
        /// (of a contraction: the kept one) elsewhere is refused, eg one that would push a cut face over its cut plane. More defects can remain
        /// than without it. null = every position
        /// </summary>
        internal Func<int, Vector3d, bool> AllowedPositionF = null;
        /// <summary>
        /// FixedVertexF as a hard constraint (the exact imprint, docs/internal/design/EXACT_IMPRINT.md 4.2): a fixed vertex is never moved
        /// and never removed (in no edit: a contraction keeps it at its position, a strip zip, a vertex removal and the separation
        /// of false contacts leave it alone), also where the coordinates are coarse. Tiny components are not removed: set
        /// RemoveTinyComponents to false with it (Apply does not remove any while FixedVertexF would lose a vertex). Without it
        /// FixedVertexF is a preference. (AllowZeroVolumePocketRemoval merges the end a of a zero-length edge into its twin b at the same position, a fixed a only into a fixed b: a vanishes, its position stays, and a vertex that only the removed fold used vanishes with it; an edge of LockedEdges or RuleLockedEdges at a or in a removed back-to-back pair refuses the merge.) More defects can remain than without it (counted as usual).
        /// </summary>
        public bool FixedHard = false;
        /// <summary>
        /// edges that no edit removes or changes (undirected vertex pairs, key LockedKey): a flip, a zip and a strip zip leave their
        /// triangles alone (a flip of a zero-area triangle's longest edge is possible with AllowZeroAreaLockedFlips, not for an edge held here), a vertex removal does not remove a vertex at one. A contraction of a locked edge is made only with
        /// AllowLockedContraction, and a contraction of another edge moves the lock of an edge at the vanishing vertex to the kept
        /// one. Changed by Apply. null: none.
        /// </summary>
        public HashSet<long> LockedEdges = null;
        /// <summary> edges that are locked by a rule, asked for every edit (eg the edges of the input between fixed vertices); null: none </summary>
        public Func<int, int, bool> LockedEdgeF = null;
        /// <summary> a locked edge may be contracted if the edit is within the bound (counted in LockedContractions) </summary>
        public bool AllowLockedContraction = false;
        /// <summary>
        /// the flip of a locked edge is allowed where it is the longest edge of a triangle of exactly zero area (three collinear doubles, eg the
        /// rounding of an exact sliver on a seam plane, #2904) and both new triangles have a positive area: the covered set is unchanged and no
        /// vertex moves; the edge a-b disappears and the chain a-c-b takes its place, so a LockedEdgeF rule for (a, b) no longer applies to it. Collinearity is decided with exact predicates. An edge held in LockedEdges or RuleLockedEdges stays refused (the sets would keep a stale key). Default false: output as before, bit for bit.
        /// </summary>
        public bool AllowZeroAreaLockedFlips = false;
        /// <summary> flips of locked edges of zero-area triangles done under AllowZeroAreaLockedFlips </summary>
        public int ZeroAreaLockedFlips;
        /// <summary>
        /// a zero-length edge (both ends at exactly the same position; fixed ends and a locked edge are allowed, an edge held in LockedEdges or
        /// RuleLockedEdges is not, nor is a vertex with an edge there) is removed by merging its end a into b: the triangles at a move to b, those
        /// that then have a repeated vertex are dropped, and triangle pairs on the same three vertices with opposite orientation (a zero-thickness
        /// fold that the merge creates) are removed together, like the plain contraction when its neighbourhood is valid (#2904). Only where the
        /// result keeps every edge of the touched triangles two-sided with one triangle per direction; no point moves and the volume is unchanged. The
        /// area of a removed fold is covered by nothing else: its distance to what stays counts as drift (MaxDrift), and a fold larger than the
        /// drift bound (MaxDisplacement times the diagonal) stays (#3250). The link of b must stay one cycle (an input vertex on the rim or a bowtie, or a merge that would split the link, is refused), and where the merge is refused the plain contraction runs as without the option. A LockedEdgeF edge at a moves to b without the rule-lock check of the plain path (LockedEdgeF(a, x) does not imply LockedEdgeF(b, x)).
        /// The same merge removes a folded pair: two crossing triangles that share an edge and whose third corners are two vertices at exactly the same position,
        /// not joined by an edge (the same triangle in both directions; on a fixed seam no move or contraction opens it, #2904). Default false: output as before, bit for bit.
        /// </summary>
        public bool AllowZeroVolumePocketRemoval = false;
        /// <summary> zero-length edges and folded pairs merged under AllowZeroVolumePocketRemoval </summary>
        public int ZeroLengthEdgesMerged;
        /// <summary>
        /// Refuses a single edit (collapse, flip, zip, move, zero-length merge) that would add a strictly down-facing triangle (the exact xy-orientation
        /// of the corners is negative: the normal points below the horizon, z is up) and more down-facing xy area than the triangles it removes
        /// have, so the edit cannot fold a surface that faced up or stood vertical over onto itself (an overhang, #2904). The facing sign is exact (no tolerance); the comparison of the two areas is in doubles and only refuses (it never commits an edit): the added down-facing area has to exceed the removed one by more than the rounding error of both sums, so a retriangulation that keeps the area is not refused. The decision is per edit; the rest of the repair continues, so a fold-free
        /// result costs no cut. Default false: output as before, bit for bit.
        /// </summary>
        public bool RejectFoldingEdits = false;
        /// <summary> edits refused under RejectFoldingEdits </summary>
        public int FoldEditsRejected;
        /// <summary> edges of LockedEdges contracted by Apply </summary>
        public int LockedContractions;
        /// <summary> edges locked by LockedEdgeF or RuleLockedEdges (not LockedEdges) that were contracted by Apply </summary>
        public int RuleLockedContractions;
        /// <summary> the key of the undirected edge (a, b) in LockedEdges </summary>
        public static long LockedKey(int a, int b) { return a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a; }
        /// <summary>
        /// edges locked by a rule, kept as a set (the exact imprint: the parts of the target's split edges, docs/internal/design/IMPRINT_SLIVER_CLEANUP.md).
        /// Locked as by LockedEdgeF while the passes and the position search run; a contraction at a vertex with such a lock
        /// to a vertex without one is refused, as for LockedEdgeF. If RuleLocksFollow and they leave a defect, the passes and the
        /// search run once more (before RemoveTinyComponents: with FixedHard, which keeps it off, only where the result is not clean without
        /// the stage) with these locks following a contraction, as LockedEdges do (the lock of an edge at the vanishing vertex moves
        /// to the kept one; a contracted one is gone, counted in RuleLockedContractions). Changed by Apply in that stage only. null: none.
        /// </summary>
        internal HashSet<long> RuleLockedEdges = null;
        /// <summary> see RuleLockedEdges: the final stage where its locks follow the contractions; it runs where the passes and the search leave a defect </summary>
        internal bool RuleLocksFollow = false;
        /// <summary> the final stage of RuleLocksFollow ran (the passes and the search left a defect) </summary>
        internal bool FollowStageRan;
        /// <summary>
        /// in the final stage of RuleLocksFollow only: a contraction that keeps the counts (no more degenerate triangles, no more
        /// intersecting pairs than before, and no fewer) is accepted as well. Some slivers can be removed only by two contractions,
        /// of which the first changes no count (#1489: a valence-3 vertex inside a needle that blocks, by the link condition, the
        /// contraction of its neighbour into the target vertex; alone, each is refused as "no gain"). Termination: a contraction removes
        /// a vertex and an edit that is not a contraction improves the counts, so (defects, vertices) falls lexicographically with every
        /// edit and the stage ends. Every other rule of the edit (drift bound, no triangle turned over, no new degenerate triangle or
        /// intersection, locks, link condition) is unchanged. Where the stage does not run, the result is bit for bit the same.
        /// Differs from the plateau variant of SNAP_ROUNDING_3D.md section 10 (no-go, owner 2026-11-15): contractions, not random position
        /// steps; no rollback, since a neutral contraction is kept and never leaves the mesh worse by the counts; deterministic
        /// </summary>
        internal bool AcceptNeutralContractionsInStage = false;
        /// <summary> the contractions of the stage that were accepted only because they keep the counts (AcceptNeutralContractionsInStage) </summary>
        internal int NeutralContractions;
        bool lastAcceptWasNeutral;
        /// <summary>
        /// in that stage, the contractions that moved a lock of RuleLockedEdges to a kept vertex off its edge (the contracted edge is not
        /// one of the set: the chain of parts now passes through that vertex), by whether the kept vertex is fixed (a target vertex);
        /// counted per contraction (an edge rerouted twice counts twice)
        /// </summary>
        internal int RuleLocksReroutedThroughFixed, RuleLocksReroutedThroughOther;
        // (during the final stage of RuleLocksFollow)
        bool followRuleLocks;
        bool locked(int a, int b)
        {
            return (LockedEdges != null && LockedEdges.Contains(LockedKey(a, b))) || rule_locked(a, b);
        }
        bool rule_locked(int a, int b)
        {
            return (LockedEdgeF != null && LockedEdgeF(a, b)) || (RuleLockedEdges != null && RuleLockedEdges.Contains(LockedKey(a, b)));
        }
        bool has_locks { get { return (LockedEdges != null && LockedEdges.Count > 0) || LockedEdgeF != null || (RuleLockedEdges != null && RuleLockedEdges.Count > 0); } }
        bool hard_fixed(int v) { return FixedHard && FixedVertexF != null && FixedVertexF(v); }
        // a triangle with a locked edge
        bool triangle_locked(int t)
        {
            if (has_locks == false) return false;
            Index3i tv = Mesh.GetTriangle(t);
            return locked(tv.a, tv.b) || locked(tv.b, tv.c) || locked(tv.c, tv.a);
        }
        /// <summary>
        /// whether FixedVertexF applies also where the coordinates are coarse (see UlpFactor). True by default. There the
        /// fixed vertices carry rounding errors of the size of the bound themselves, and keeping them can make the edits
        /// on the others cascade beyond it; ExactMeshBoolean, whose fixed vertices are the rounded input vertices, sets
        /// it to false
        /// </summary>
        public bool FixedWhereCoarse = true;
        /// <summary> passes over the defects (0: no pass and no position search; the defects are counted, and what does not depend on the passes still runs: the contact steps and the removal of tiny components) </summary>
        public int MaxPasses = 4;
        /// <summary>
        /// bounds the time on meshes with many defects that cannot be repaired: proposed edits evaluated at most, per
        /// defect found at the start (plus 10000), and exact triangle pair tests in the evaluations at most
        /// (EvaluationLimitReached tells; the result is valid, the defects left are counted). The candidates of the
        /// position search count like the edits of the passes
        /// </summary>
        public int MaxEvaluationsPerDefect = 50;
        /// <summary>
        /// the final stage of RuleLocksFollow only: the evaluations per defect that the whole run may use once the stage starts, if larger than
        /// MaxEvaluationsPerDefect (the limit is then 10000 plus this value per initial defect; 0: no change). The position search of the stage
        /// proposes 26 x 8 moves per corner, which used up the limit on clusters of 23 slivers (#1489). Raised when the stage starts, so a run
        /// that does not reach the stage, or whose limit is reached before it, is as before; only a result that is not clean without the stage can differ
        /// </summary>
        internal int StageMaxEvaluationsPerDefect = 0;
        /// <summary>
        /// effort budget for hopeless inputs: no edit is evaluated once the effort of the evaluations exceeds it: the exact
        /// triangle pair tests they made plus the box neighbours they enumerated divided by 16 (#2380, owner 2026-12-07; before,
        /// every enumerated neighbour counted as a test), grown with the initial defects by up to PairTestsMaxGrowth times
        /// (PairTestsDefectScale) (the last evaluation may pass it by its own tests; 0 stops once one pair test was made; see
        /// MaxEvaluationsPerDefect). Measured (November 2026, after #327): 5M instead of 20M lost and gained no clean result
        /// (generated families 1340 of 1512 clean, Thingi10K self-unions 336 of 799, six rotated Thingi10K booleans 0 of
        /// 18 at 5M to 80M) and cut the time of the cases that reach it (rounding of the rotated cases 193 to 96 s).
        /// ExactMeshBoolean.RoundingMaxPairTests and MeshRobustRepair.RoundingMaxPairTests pass it through
        /// </summary>
        public long MaxPairTests = 5000000;
        /// <summary>
        /// the budget grows with the work (RC4a, owner 2026-11-17): the effective budget is MaxPairTests times
        /// min(max(1, D / PairTestsDefectScale), PairTestsMaxGrowth), D the initial defects (intersecting pairs, degenerate
        /// triangles, contacts the rounding made). With the defaults: min(max(5M, 250 D), 20M) (the scale was 50000, 100 D, until #2763: owner 2026-12-16, measured on real models that needed 1.03 to 1.6 times the budget they had). A repair that finished within
        /// MaxPairTests is unchanged, bit for bit (the budget is only compared with the count). Measured on the abc-chained
        /// cases that reached 5M: unions and intersections of a model with its 1-ulp copy needed 64 to 83 pair tests per
        /// defect and at most 12.7M to finish clean (docs/research/BOOLEAN_TRIAGE_2026-11.md, RC4a). The ceiling bounds the time
        /// where more pair tests buy nothing: unlimited, a difference that ends empty and clean at any budget took 112M pair
        /// tests and 60 s. 0 or less: no growth
        /// </summary>
        public double PairTestsDefectScale = 20000;
        /// <summary> the most the budget grows with the defects, as a factor of MaxPairTests (PairTestsDefectScale); 4: 20M </summary>
        public double PairTestsMaxGrowth = 4;
        /// <summary>
        /// the budget counts per part (#2763, owner 2026-12-15): the defects at the start are grouped by the connected component of the mesh they lie in (a
        /// pair of triangles joins the components of both, a false contact does not), and each group gets the budget its own defects would give alone (MaxPairTests grown by
        /// PairTestsDefectScale) in proportion to its triangles (PairTestsPartTriangles). The effective budget is the sum over the groups, at most this many (the ones that add most), at most MaxPairTests times PairTestsMaxGrowth (the old ceiling, 20M; MaxPairTests where the growth is off), at least the budget of all defects as one group. The budget is one pool, larger with the parts: two disjoint prisms that each needed 36 to 49 % of the budget alone (their efforts add up, and more: 0.85 to 1.86 times the sum) ran out of it together. Parts that touch only at a vertex are separate parts. One group (any mesh in one piece, or one part
        /// holding all defects): the budget as before, bit for bit. 1 or less: one budget for the mesh, as before #2763
        /// </summary>
        public int PairTestsMaxParts = 8;
        /// <summary>
        /// the triangles at which a group has its full budget (PairTestsMaxParts): a group with fewer triangles adds that share of the budget its defects would give,
        /// so specks of debris do not raise the budget of the real work (Opus review of #2763: seven one-triangle specks gave 8 times the budget). The weight is the
        /// size and not the defects: the effort of an evaluation follows the mesh, and prism pairs whose defects sit almost all in one prism needed the budget of both
        /// (2 of 87, #2763). The result is never below the budget of all defects as one group. 0: every group counts in full
        /// </summary>
        public double PairTestsPartTriangles = 1000;
        // the effective budget of the last Apply
        long pairBudget;
        internal long PairBudget { get { return pairBudget; } }
        /// <summary> the repair stopped at MaxEvaluationsPerDefect or MaxPairTests: from there on no edit is proposed (see SmallestRejectedDrift) </summary>
        public bool EvaluationLimitReached;
        /// <summary>
        /// remove closed components that are tiny or thin and keep a degenerate triangle or were edited, where their coordinates do not
        /// resolve them, a defect is left in them or the edits changed their volume by more than a factor 2 (see class comment)
        /// </summary>
        public bool RemoveTinyComponents = true;

        /// <summary> intersecting triangle pairs and degenerate triangles before the repair </summary>
        public int InitialIntersections, InitialDegenerate;
        /// <summary> intersecting triangle pairs and degenerate triangles after the repair (exact, see class comment) </summary>
        public int RemainingIntersections, RemainingDegenerate;
        /// <summary> edits applied (see class comment) </summary>
        public int Collapses, Flips, Moves, Zips;
        /// <summary> of the Zips: strips of degenerate triangles zipped at once (see class comment) </summary>
        public int StripZips;
        /// <summary>
        /// of the Moves: those of the position search after the passes (see class comment): a corner of a defect that is
        /// left, moved to one of a fixed set of positions within the drift that is left at it
        /// </summary>
        public int PositionSearchMoves;
        /// <summary> the joint moves of two vertices (search_pairs, the last resort for a degenerate triangle that no other edit removes); also counted in Moves, not in PositionSearchMoves </summary>
        public int JointMoves;
        /// <summary>
        /// of the JointMoves: those that moved a corner that the repair holds fixed (FixedVertexF, where it applies: not in a coarse component with
        /// FixedWhereCoarse false; a preference, FixedHard false; never a hard-fixed one), after the free corners found no pair (the extension of the joint stage, see class comment). Reset by every Apply
        /// </summary>
        public int JointMovesWithFixedCorner;
        /// <summary> of the JointMoves: those of the conflict stage (ConflictSearch), the last resort for a crossing that no other edit removes </summary>
        public int ConflictMoves;
        // for tests: the evaluations of the conflict stage in the last Apply (single moves looked at, and joint moves proposed to improves)
        internal long ConflictSearchProposals;
        // for tests: the moves the position search proposed in the last Apply
        internal long PositionSearchProposals;
        // for tests: the joint moves proposed (to improves) in the last Apply
        internal long JointSearchProposals;
        // for tests: the cheap probes (pair_removes_bad) of the joint stage in the last Apply
        internal long JointProbes;
        // for tests: the passes are left out, so that the position search is the only repair
        internal bool SearchWithoutPasses;
        // for tests: the rounds of search and passes at most (to show what the later rounds repair)
        internal int MaxSearchRounds = int.MaxValue;
        /// <summary>
        /// the tolerance in units in the last place of the largest coordinate: the bound maxLength is the largest of
        /// MaxDisplacement times the diagonal (of the largest component), UlpFactor times ulp(largest absolute coordinate
        /// of the vertex's own connected component: a part far from the origin gets its coarser bound without the others)
        /// and AbsoluteTolerance.
        /// Far from the origin compared to its size (eg UTM coordinates), a mesh's rounding errors exceed the relative
        /// bound; there the ulp term lets the edits remove what the rounding broke (owner decision of 2026-11-02, 256:
        /// 0.24 micrometres at 5.7e6). It changes nothing unless the largest coordinate exceeds about 1.75e8 times the
        /// diagonal (docs/internal/design/SAFE_ROUNDING.md section 5). 0 turns it off.
        /// </summary>
        public double UlpFactor = 256;
        /// <summary>
        /// the order in which the repair tries its edits (#2641): 0 = the default; bit 1 = the degenerate triangles from the largest to the
        /// smallest; bit 2 = the other end of an edge is kept first when it is contracted. Every value gives a correct repair (the same
        /// exact checks decide), but a different path: a refusal of one order can be clean in another. 0 is bit for bit the order before.
        /// </summary>
        public int OrderVariant;
        /// <summary>
        /// an absolute tolerance the caller sets (eg 1e-6 for metres in GIS), see UlpFactor; 0 = none. Like the other
        /// terms it also bounds the edges contracted and the thickness of the closed components removed as thin. Unlike
        /// the ulp term it does not switch on what applies where the coordinates are coarse (vertex removals, fixed
        /// vertices not kept)
        /// </summary>
        public double AbsoluteTolerance = 0;
        /// <summary>
        /// of the edits: vertices of valence 3 removed, either where the rounding put them onto the position of another
        /// vertex (only with SharedPositionsTouch, and only where the ulp term of the bound is active, see UlpFactor), or, at any coordinates,
        /// a corner of a degenerate triangle that nothing else repaired
        /// </summary>
        public int VertexRemovals;
        /// <summary>
        /// the bound on the drift, the largest of the three terms (see UlpFactor), per connected component from its own
        /// bounds; this is the largest over the components
        /// </summary>
        public double MaxLength { get { return maxLength; } }
        /// <summary>
        /// the smallest drift that a proposed edit rejected by the bound would have needed (infinity if none was
        /// rejected): how large the bound would have to be for that edit (StrictRounding of ExactMeshBoolean reports it).
        /// Edits that are not proposed (contractions of edges longer than the bound, longer moves) are not counted, nor are
        /// the candidates of the position search (they are within the bound by their size, up to rounding). Where
        /// the repair stopped at its effort limit (EvaluationLimitReached), no edit is proposed after the limit: the
        /// value is then the smallest over the edits proposed before it, at least the smallest a rejected edit of a
        /// repair without the limit would have needed (before, the passes went on proposing past the limit only to
        /// find that value, most of the time of such a repair; the mesh is the same)
        /// </summary>
        public double SmallestRejectedDrift;
        /// <summary>
        /// a location of a defect left after the repair, in the coordinates of the mesh the repair was given, by the first that applies:
        /// the centroid of a degenerate triangle, else of an intersecting one; the first vertex of a contact made by the rounding; the
        /// centre of the box of the first component kept for ScaleDisparity; the centre of the box of the first removed component that
        /// counts in RemovedResolvable (RemovedComponentInfo.Bounds, when it was removed; #1805). Vector3d.Zero where no defect is
        /// located (a defect may also lie at the origin)
        /// </summary>
        public Vector3d RemainingDefectAt;
        /// <summary> true where RemainingDefectAt holds a location (it is Vector3d.Zero otherwise) </summary>
        internal bool RemainingDefectLocated;
        /// <summary>
        /// the two parts of the text of a strict rounding that is not clean (ExactMeshBoolean, RoundingNotClean) that depend on what blocked it
        /// (#1805). head: where nothing but removed components that their coordinates resolve (RemovedResolvable) blocks the rounding, it names
        /// the first of them (reason, triangles, thickness, the centre of its box), else empty. at: ", eg at x y z" where RemainingDefectAt is
        /// located (RemainingDefectLocated), else empty (no location is claimed), after the number of crossed contact edges where some are left
        /// </summary>
        internal void DescribeBlocker(out string head, out string at)
        {
            var inv = System.Globalization.CultureInfo.InvariantCulture;
            head = "";
            at = RemainingDefectLocated ? string.Format(inv, ", eg at {0:R} {1:R} {2:R}", new object[] { RemainingDefectAt.x, RemainingDefectAt.y, RemainingDefectAt.z }) : "";
            if (crossed_left() > 0)
                at = string.Format(inv, ", {0} edges where the solid touches itself with the sheets crossed{1}", crossed_left(), at);
            if (RemovedResolvable == 0 || RemainingIntersections != 0 || RemainingDegenerate != 0 || RemainingFalseContacts != 0 || crossed_left() != 0
                || ScaleDisparity != 0 || ScaleNotFinite || OutsideRange)
                return;
            foreach (RemovedComponentInfo info in RemovedComponentInfos) {
                if (info.Resolvable == false)
                    continue;
                Vector3d c = info.Bounds.Center;
                string what = string.Format(inv, "({0}, {1} triangles, thickness {2:G3}) at {3:R} {4:R} {5:R}", new object[] { info.Reason, info.Triangles, info.Thickness, c.x, c.y, c.z });
                head = RemovedResolvable == 1
                    ? string.Format(inv, "1 resolvable component removed {0}: ", new object[] { what })
                    : string.Format(inv, "{0} resolvable components removed, the first {1}: ", new object[] { RemovedResolvable, what });
                return;
            }
        }
        /// <summary>
        /// true where nothing but removed components that their coordinates resolve (RemovedResolvable) blocks the repair and each of them was no
        /// thicker than maxThickness and MaxLength (RemovedComponentInfo.MeasuredThickness: 2 |V| / A before the edits, positive area, and measured); volume: the summed |volume| of those (#2642,
        /// ExactMeshBoolean.AcceptThinRemovedThickness).
        /// </summary>
        internal bool OnlyThinRemovedBlocks(double maxThickness, out double volume)
        {
            return OnlyResiduesBlock(maxThickness, 0, out volume);
        }

        // OnlyThinRemovedBlocks with acceptedDegenerate degenerate triangles left that the caller accepts (DegenerateLeftFromInputs); with any, no removed component is needed
        internal bool OnlyResiduesBlock(double maxThickness, int acceptedDegenerate, out double volume)
        {
            volume = 0;
            if ((RemovedResolvable == 0 && acceptedDegenerate == 0) || RemainingIntersections != 0 || RemainingDegenerate != acceptedDegenerate || RemainingFalseContacts != 0 || crossed_left() != 0
                || ScaleDisparity != 0 || ScaleNotFinite || OutsideRange)
                return false;
            foreach (RemovedComponentInfo info in RemovedComponentInfos) {
                if (info.Resolvable == false)
                    continue;
                // (what was measured before the edits, with a positive finite area: a thickness of 0 from no area is not thin; NotMeasured: unknown)
                if (info.MeasuredBefore == false || !(info.MeasuredArea > 0) || !(info.MeasuredThickness <= maxThickness && info.MeasuredThickness <= maxLength))
                    return false;
                volume += Math.Abs(info.MeasuredVolume);
            }
            return true;
        }

        // the triangles of Mesh that RemainingDegenerate counts
        List<int> degenerateLeft;
        /// <summary>
        /// how many of the degenerate triangles left (RemainingDegenerate) are triangles of an input as it was given: the same three corners, bit for bit, in any
        /// order, and not degenerate for that input alone (area above DegenerateArea times the square of the diagonal of its box). The test of a result
        /// grows with the size of the result, so a tiny triangle of one input can be below it next to a larger other input, although nothing changed it
        /// (#1786, ExactMeshBoolean.AcceptInputDegenerates)
        /// </summary>
        internal int DegenerateLeftFromInputs(List<DMesh3> inputs)
        {
            if (RemainingDegenerate == 0 || degenerateLeft == null)
                return 0;
            var left = new Dictionary<(Vector3d, Vector3d, Vector3d), int>();
            foreach (int t in degenerateLeft) {
                var k = corners_key(Mesh, t);
                left.TryGetValue(k, out int n);
                left[k] = n + 1;
            }
            int found = 0;
            foreach (DMesh3 m in inputs) {
                var box = AxisAlignedBox3d.Empty;
                foreach (int t in m.TriangleIndices()) {
                    Index3i tv = m.GetTriangle(t);
                    box.Contain(m.GetVertex(tv.a)); box.Contain(m.GetVertex(tv.b)); box.Contain(m.GetVertex(tv.c));
                }
                double diag = box.DiagonalLength, limit = DegenerateArea * diag * diag;
                foreach (int t in m.TriangleIndices()) {
                    var k = corners_key(m, t);
                    if (left.TryGetValue(k, out int n) && area_of(m, t) > limit) {
                        found += n;
                        left.Remove(k);
                    }
                }
            }
            return found;
        }

        /// <summary>
        /// how many of the degenerate triangles left (RemainingDegenerate) are triangles of the given mesh as they were: the same three corners, bit for bit, in
        /// any order, each triangle of the given mesh counted once. For an operation that cuts one mesh (ExactMeshImprint): what it was handed is no defect of its rounding
        /// </summary>
        internal int DegenerateLeftAsGiven(DMesh3 given)
        {
            if (RemainingDegenerate == 0 || degenerateLeft == null)
                return 0;
            var left = new Dictionary<(Vector3d, Vector3d, Vector3d), int>();
            foreach (int t in degenerateLeft) {
                var k = corners_key(Mesh, t);
                left.TryGetValue(k, out int n);
                left[k] = n + 1;
            }
            int found = 0;
            foreach (int t in given.TriangleIndices()) {
                var k = corners_key(given, t);
                if (left.TryGetValue(k, out int n) && n > 0) {
                    ++found;
                    left[k] = n - 1;
                }
            }
            return found;
        }

        /// <summary> true where IsClean is false only because of degenerate triangles of the given mesh that are left as they were (found of them) </summary>
        internal bool CleanExceptAsGiven(DMesh3 given, out int found)
        {
            found = DegenerateLeftAsGiven(given);
            // (OnlyResiduesBlock would also take a removed component without thickness, which IsClean does not)
            return RemovedResolvable == 0 && OnlyResiduesBlock(0, found, out _);
        }

        // the corners of a triangle in the order of their coordinates (-0 counts as 0)
        internal static (Vector3d, Vector3d, Vector3d) corners_key(DMesh3 mesh, int t)
        {
            Index3i tv = mesh.GetTriangle(t);
            var zero = new Vector3d(0.0, 0.0, 0.0);
            Vector3d a = mesh.GetVertex(tv.a) + zero, b = mesh.GetVertex(tv.b) + zero, c = mesh.GetVertex(tv.c) + zero;
            if (b.CompareTo(a) < 0) { Vector3d s = a; a = b; b = s; }
            if (c.CompareTo(b) < 0) { Vector3d s = b; b = c; c = s; }
            if (b.CompareTo(a) < 0) { Vector3d s = a; a = b; b = s; }
            return (a, b, c);
        }

        static double area_of(DMesh3 mesh, int t)
        {
            Index3i tv = mesh.GetTriangle(t);
            Vector3d a = mesh.GetVertex(tv.a);
            return 0.5 * (mesh.GetVertex(tv.b) - a).Cross(mesh.GetVertex(tv.c) - a).Length;
        }
        /// <summary>
        /// (diagnostics, #2642) the text with every removed component that counts in RemovedResolvable, one entry each (at most 8): reason, whether it was measured before
        /// the edits, its thickness then, and its triangles; for the text of a strict rounding that AcceptThinRemovedThickness did not accept
        /// </summary>
        internal string WithRemovedResolvable(string text)
        {
            var inv = System.Globalization.CultureInfo.InvariantCulture;
            var sb = new System.Text.StringBuilder(text).Append("; removed solids that count: ");
            int n = 0;
            foreach (RemovedComponentInfo info in RemovedComponentInfos) {
                if (info.Resolvable == false)
                    continue;
                if (n++ == 8)
                    break;
                sb.Append(n == 1 ? "" : ", ").Append(string.Format(inv, "({0}, {1}, {2} triangles, thickness {3:G3})", new object[] { info.Reason, info.MeasuredBefore ? "measured" : "not measured", info.Triangles, info.MeasuredThickness }));
            }
            return sb.ToString();
        }
        // the centre of the box of the first component kept for ScaleDisparity in this Apply (#1805)
        bool scaleDisparityLocated;
        Vector3d scaleDisparityAt;
        /// <summary> the most triangles of a strip that is zipped at once </summary>
        public int MaxStripTriangles = 64;
        // strips proposed at most per degenerate triangle (see try_strip)
        const int MaxStripProposals = 32;
        /// <summary> components, and their triangles, removed as tiny or thin (RemoveTinyComponents) </summary>
        public int RemovedComponents, RemovedTriangles;
        /// <summary> why a closed component was removed (RemovedComponentInfo.Reason; see the class comment and remove_tiny_components) </summary>
        public enum RemovalReasons
        {
            /// <summary> edited by the repair, and thinner than ResolutionUlps units in the last place of its largest coordinate before the edits: its coordinates do not resolve it </summary>
            BelowResolution,
            /// <summary> of numerically zero volume (thinner than one unit in the last place, #1067): not edited, or edited and of zero volume after the edits </summary>
            ZeroVolume,
            /// <summary> not edited, tiny, inside out and enclosed by nothing (a residue, #1067) </summary>
            InsideOutResidue,
            /// <summary> edited, tiny or thin by the bound, and a degenerate triangle, an intersection or a contact made by the rounding is left in it </summary>
            StillDefective,
            /// <summary> edited, tiny or thin by the bound, and the edits changed its volume by more than a factor 2 (or its sign) </summary>
            VolumeChanged,
            /// <summary> edited, tiny or thin by the bound, and not measured before the edits (it was neither then): removed as before #1216 </summary>
            NotMeasured,
            /// <summary> thinner than ResolutionUlps units in the last place, and put on the wrong side of the surface, or turned over, by the rounding (#3463) </summary>
            WrongSide,
            /// <summary> not wrong itself, but it lay inside of a part that was removed, and is on the wrong side of the surface without it: the wall of the hollow space of a thin solid (#3609) </summary>
            EnclosingPartRemoved
        }
        /// <summary> one closed component that the repair removed (RemovedComponentInfos) </summary>
        public sealed class RemovedComponentInfo
        {
            /// <summary> its triangles when it was removed </summary>
            public int Triangles;
            /// <summary>
            /// area and volume (signed) before the edits where it was measured then (every Reason but ZeroVolume, InsideOutResidue and
            /// NotMeasured: there as removed); in the coordinates of the mesh the repair was given
            /// </summary>
            public double Area, Volume;
            /// <summary> 2 |Volume| / Area (the thickness of a slab), and the same in units in the last place of its largest coordinate </summary>
            public double Thickness, ThicknessUlps;
            /// <summary> its box when it was removed </summary>
            public AxisAlignedBox3d Bounds;
            /// <summary> why it was removed </summary>
            public RemovalReasons Reason;
            /// <summary>
            /// counted in RemovedResolvable: removed as StillDefective, VolumeChanged or (edited) ZeroVolume and, before the edits, at
            /// least 256 units in the last place of its largest coordinate and at least 1e-3 of the bound thick, or removed as NotMeasured.
            /// Never: BelowResolution, InsideOutResidue and the ZeroVolume of a component no edit touched
            /// </summary>
            public bool Resolvable;
            /// <summary>
            /// area, volume and thickness (2 |V| / A) as measured before the edits, where they were (every Reason but NotMeasured, and the untouched
            /// ZeroVolume and InsideOutResidue, which no edit changed); for ZeroVolume (edited) they differ from Area, Volume and Thickness, which
            /// are those after the edits. MeasuredBefore is false for NotMeasured: nothing is known of its thickness then (#2642)
            /// </summary>
            internal double MeasuredArea, MeasuredVolume, MeasuredThickness;
            internal bool MeasuredBefore;
        }
        /// <summary> the removed components (RemovedComponents of them), in the order of their removal </summary>
        public List<RemovedComponentInfo> RemovedComponentInfos = new List<RemovedComponentInfo>();
        /// <summary>
        /// of the removed components: those removed as StillDefective or VolumeChanged (or, edited, as ZeroVolume) that were, before the edits, at least 256 units in
        /// the last place of their largest coordinate thick (the multiple of the bound's ulp term, UlpFactor's default) and at least 1e-3
        /// of the bound (MaxLength of the component: 1e-8 of the diagonal by default), and those removed as NotMeasured: solids of the
        /// exact result that matter at the scale of the mesh (#1216). With any, the repair is not clean (IsClean; owner 2026-11-22). A
        /// thinner one is listed and leaves the repair clean: the slivers between copies a few ulps apart (4 to some tens of ulps where
        /// they lie near a coordinate plane), and the residues between a result that an earlier rounding repaired and the surface it came
        /// from, which are as thick as that repair's drift (a chain of booleans)
        /// </summary>
        public int RemovedResolvable;
        /// <summary> an edited component thinner than this many units in the last place of its largest coordinate is not resolved by its coordinates and goes (owner 2026-11-22, #1216) </summary>
        internal const double ResolutionUlps = 4;
        /// <summary>
        /// a removed component makes the repair not clean if it is at least this many units in the last place of its largest coordinate
        /// thick and at least ReportBoundFraction of the bound (owner 2026-11-22, #1216)
        /// </summary>
        internal const double ReportUlps = 256;
        /// <summary>
        /// the second condition of ReportUlps: at least this fraction of the bound maxLength of the component (1e-8 of the diagonal with the
        /// default MaxDisplacement). The residue between a result that an earlier rounding repaired and the surface it came from is as
        /// thick as that repair's drift, whatever its ulps: in a chain of booleans such residues are the normal case, not a lost solid
        /// </summary>
        internal const double ReportBoundFraction = 1e-3;
        /// <summary>
        /// the largest drift of an applied edit, absolute: a bound on the Hausdorff distance between the repaired surface
        /// and the surface at the start, without the removed components (see the class comment; up to an absolute
        /// rounding error of a few ulps of the largest coordinate per edit); at most MaxDisplacement times the diagonal
        /// </summary>
        public double MaxDrift;
        /// <summary>
        /// the signed volume of the mesh when Apply() started (the rounded mesh, before any edit) and when it returned (after the edits and
        /// without the components removed as tiny or thin, whose volumes are in RemovedComponentInfos). For a closed, outward oriented mesh
        /// the volume it encloses; for an open mesh the same sum over its triangles, which is not a volume. Both are computed in doubles
        /// about the centre of the box of the mesh's triangles at the start, so the difference is not lost far from the origin. Equal, bit
        /// for bit, when the repair changed nothing. Not a number or infinite, both, where a coordinate of a triangle is not finite, and
        /// also with finite coordinates outside the supported range (OutsideRange: Apply returns early, the volumes are computed all the
        /// same), where the products of the sum overflow (coordinates towards 1e308). The repair bounds the distance the surface moves (MaxDrift), not the volume: on a thin solid a
        /// small move of a vertex whose triangles cover a large face can change the volume by a share that matters
        /// (docs/research/ROUNDING_THIN_VOLUME_2026-11.md)
        /// </summary>
        public double VolumeBefore, VolumeAfter;
        /// <summary>
        /// VolumeAfter - VolumeBefore: the volume of the repaired mesh minus that of the rounded one, 0 when the repair changed nothing. It
        /// includes minus the volume of the components removed as tiny or thin (RemovedComponentInfos; VolumeAfter is without them), so
        /// the bound below holds for the moves of the surface only when RemovedComponents is 0. For an open mesh it is not a volume (see
        /// VolumeBefore), and it is not finite where VolumeBefore is not. The repair moves the surface by up to
        /// MaxDisplacement of the diagonal (MaxDrift is the farthest it moved), not by "tiny amounts", so the volume of a boolean's result
        /// differs from that of the exact solid by about this much plus the rounding of the vertices (a few ulps per vertex): on a chain
        /// of cuts the changes add up (#2571). A caller that needs the volume of the exact solid uses ExactMeshBoolean with SafeRounding = false
        /// (contacts stay, see Contacts) or ResultExactVertices
        /// </summary>
        public double VolumeChange { get { return VolumeAfter - VolumeBefore; } }
        /// <summary>
        /// with SharedPositionsTouch and the exact points of the vertices known (ExactMeshBoolean): positions where the
        /// rounding put vertices of different exact points, before and after the repair. Unlike vertices of one exact
        /// point (where solids touch), these are contacts the exact solid does not have; the repair separates them by
        /// tiny moves of a vertex, checked exactly like every edit. 0 when the exact points are not known
        /// </summary>
        public int InitialFalseContacts, RemainingFalseContacts;

        // the id of the exact point of a vertex (vertices of one exact point have the same id), -1 if not known;
        // ExactMeshBoolean sets it (see InitialFalseContacts)
        internal Func<int, int> PointIdF = null;

        // called once before the first edit for a defect, not for a mesh without any: for a caller that needs the mesh as it was
        internal Action BeforeEdits = null;
        /// <summary>
        /// closed components that would have been removed as thin (thinner than the bound, which is relative to the largest
        /// component's diagonal) but hold real volume for their area (|V| at least 1e-3 times area^1.5): kept, and the
        /// result is not clean. Components removed as tiny (area below 1e4 DegenerateArea times the square of that
        /// diagonal) are not counted: they go, as SAFE_ROUNDING.md section 1 decides, also where a long thin component
        /// sets the diagonal (eg a rod of length 1e8 makes a unit part tiny). Also counted: the components kept because their
        /// removal would have emptied a mesh whose input is itself thin or tiny (KeepWhenEmptied, #985)
        /// </summary>
        public int ScaleDisparity;
        /// <summary>
        /// set by ExactMeshBoolean where an exact input is itself thin or tiny by the tests of the component removal
        /// (IsThinOrTiny): if the removal would leave nothing of a non-empty mesh, nothing is removed (#985, owner 2026-11-17)
        /// </summary>
        internal bool KeepWhenEmptied;
        /// <summary> the components kept by KeepWhenEmptied (also counted in ScaleDisparity) </summary>
        internal int KeptWhenEmptied;

        /// <summary>
        /// whether the mesh would be removed as tiny or thin by remove_tiny_components, judged as that judges it: by its
        /// largest connected component (the largest diagonal of a component's triangle box, which sets the scale) against
        /// that diagonal and maxDisplacement of it: area below 1e4 degenerateArea diagonal^2, or closed with 2 |V| below
        /// maxDisplacement diagonal area and |V| below 1e-3 area^1.5 (a flattened or needle-like solid). Without the ulp and
        /// absolute terms of the removal's bound: where they would widen it, this says false, which keeps the removal as it was
        /// </summary>
        internal static bool IsThinOrTiny(DMesh3 mesh, double maxDisplacement, double degenerateArea)
        {
            if (mesh == null || mesh.TriangleCount == 0)
                return false;
            double bestDiag = -1, bestArea = 0, bestVolume = 0;
            bool bestClosed = false;
            foreach (List<int> comp in connected_components(mesh)) {
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                double area = 0, volume = 0;
                bool closed = true;
                // (the volume relative to a point of the component, against cancellation far from the origin)
                Vector3d o = mesh.GetVertex(mesh.GetTriangle(comp[0]).a);
                foreach (int t in comp) {
                    Index3i tv = mesh.GetTriangle(t);
                    Vector3d a = mesh.GetVertex(tv.a), b = mesh.GetVertex(tv.b), c = mesh.GetVertex(tv.c);
                    box.Contain(a); box.Contain(b); box.Contain(c);
                    area += 0.5 * (b - a).Cross(c - a).Length;
                    volume += (a - o).Dot((b - o).Cross(c - o)) / 6;
                    Index3i te = mesh.GetTriEdges(t);
                    closed &= mesh.IsBoundaryEdge(te.a) == false && mesh.IsBoundaryEdge(te.b) == false && mesh.IsBoundaryEdge(te.c) == false;
                }
                double diag = box.DiagonalLength;
                if (diag > bestDiag) {
                    bestDiag = diag; bestArea = area; bestVolume = volume; bestClosed = closed;
                }
            }
            if (!(bestDiag > 0) || double.IsInfinity(bestDiag) || double.IsNaN(bestArea))
                return false;
            if (bestArea < 1e4 * degenerateArea * bestDiag * bestDiag)
                return true;
            return bestClosed && 2 * Math.Abs(bestVolume) < maxDisplacement * bestDiag * bestArea
                && Math.Abs(bestVolume) < 1e-3 * bestArea * Math.Sqrt(bestArea);
        }
        /// <summary>
        /// a component's diagonal is not finite (coordinates that are not finite, or finite ones whose extent overflows,
        /// beyond about 1e154): the tolerances are NaN, every edit is rejected, nothing is removed, degenerate triangles are
        /// found only by the exact test, and the repair is not clean
        /// </summary>
        public bool ScaleNotFinite;
        /// <summary>
        /// a coordinate of a triangle is outside the supported range (class comment): nonzero with a magnitude outside
        /// [2^-200, 2^200], subnormal numbers included. Apply() returns false at once and leaves the mesh as it is; the repair is
        /// not clean (before, the rounding removed whole meshes below 2^-280 as tiny and reported them clean)
        /// </summary>
        public bool OutsideRange;
        /// <summary>
        /// no self-intersections (also none in an edge where the solid touches itself, RemainingCrossedContacts), no degenerate triangles and no
        /// contacts made by the rounding remain, no component was
        /// kept for ScaleDisparity, the scale is finite (ScaleNotFinite), the coordinates are in the supported range (OutsideRange)
        /// and no component was removed that its coordinates resolve (RemovedResolvable, #1216). NotCleanReason names what blocks it
        /// </summary>
        public bool IsClean { get { return RemainingIntersections == 0 && RemainingDegenerate == 0 && RemainingFalseContacts == 0 && crossed_left() == 0 && ScaleDisparity == 0 && ScaleNotFinite == false && OutsideRange == false && RemovedResolvable == 0; } }

        /// <summary> the same settings and counts, for a copy of the mesh </summary>
        internal MeshRoundingRepair WithMesh(DMesh3 mesh)
        {
            var r = (MeshRoundingRepair)MemberwiseClone();
            r.Mesh = mesh;
            return r;
        }

        public MeshRoundingRepair(DMesh3 mesh)
        {
            Mesh = mesh;
        }

        // the scale of the tolerances: the largest connected component's diagonal (vertices joined by triangles), and
        // the ulp term per component: a component far from the rest does not make the others' triangles degenerate or
        // their bound coarse. Per vertex its component; per component the degenerate area, the drift bound and whether
        // the ulp term of the bound is active (see UlpFactor). maxLength is the largest bound, for MaxLength
        int[] componentOf;
        DMesh3 nestingMesh;                 // (in_the_solid_of_the_others: a copy of the mesh when it is first asked, and its tree)
        DMeshAABBTree3 nestingTree;
        bool nestingClosed;
        double[] areaEpsC, sizeAreaC, maxLengthC;
        bool degenerateUsesAllBox;
        double degenerateAreaSize;
        bool[] coarseC;
        double maxLength;
        bool anyCoarse;
        double areaEps_of(int v) { return areaEpsC[componentOf[v]]; }
        // DegenerateArea times the largest component's diagonal squared: the scale of the guards that are not the
        // degenerate test (tiny components, triangles that may turn over in an edit), which a box of components side by
        // side must not make coarser
        double sizeArea_of(int v) { return sizeAreaC[componentOf[v]]; }
        double maxLength_of(int v) { return maxLengthC[componentOf[v]]; }
        bool coarse_at(int v) { return coarseC[componentOf[v]]; }
        // the drift (see the class comment; docs/internal/design/SAFE_ROUNDING_D1_DRIFT.md section 3). Per triangle id: its reference
        // corners (anchors, three per id in the order of its corners: where its corners were when its bound was last
        // certified) and its carried bound; the bound of a triangle is the carried bound plus the largest distance of a
        // corner to its anchor
        Vector3d[] refAnchor;
        double[] refCarry;
        // a triangle that a contraction collapsed: its anchors and carried bound, and per corner the vertex it collapsed
        // onto (two or three of them the same); its points lie on that vertex or edge of the mesh. Listed at each of
        // these vertices; lost: a later edit removed that vertex or edge and took the ghost's bound over
        sealed class Ghost
        {
            public Index3i at;
            public Vector3d a0, a1, a2;
            public double carry;
            public bool lost;
        }
        Dictionary<int, List<Ghost>> ghostsAt;
        // for the proposed edit: the bound it was accepted with, whether it is a displacement edit (a move or a
        // contraction: the same triangles with a corner moved or renamed) and then its kept and vanishing vertex, the
        // ghosts it makes and the ghosts it loses
        double editDrift;
        bool editMoves, editKeptMoved;
        int editKept, editGone;
        // the second moved vertex of a joint move, or -1
        int editKept2 = -1;
        readonly List<Ghost> editGhosts = new List<Ghost>();
        readonly List<Ghost> editLost = new List<Ghost>();
        // the ids of the triangles the applied edit added, in the order of added (set by the edit before commit_drift)
        readonly List<int> addedIds = new List<int>();
        // (reused by proposed_drift) the removed triangles, the corners of the removed triangles, the removed triangles
        // an added one keeps the reference of
        readonly HashSet<int> editRemovedSet = new HashSet<int>();
        readonly HashSet<int> editCorners = new HashSet<int>();
        readonly List<bool> editKeptRef = new List<bool>();
        // for tests: the ghosts made and lost in the last Apply
        internal int GhostsMade, GhostsLost;
        // for tests: edits that Apply makes in this order instead of the repair, each checked by the drift bound only
        // (not by the defects), then it returns; ScriptAccepted says which were applied. Kind: Collapse (A into B, B
        // kept at P), Move (A to P), MovePair (A to P and B to Q), Flip (the edge A-B), RemoveVertex (A, of valence 3), Measure (no
        // edit: the records around A replaced by measured ones, measure_component)
        internal enum ScriptKind { Collapse, Move, Flip, RemoveVertex, MovePair, Measure }
        internal struct ScriptEdit
        {
            public ScriptKind Kind;
            public int A, B;
            public Vector3d P, Q;
        }
        internal List<ScriptEdit> Script;
        internal readonly List<bool> ScriptAccepted = new List<bool>();
        // components whose box (all triangles) has a diagonal above this many times the largest component's are far
        // apart: the degenerate area is then relative to the largest component, not to the box (component_scales)
        const double FarApart = 100;
        // triangles above this many times the degenerate area must not turn over in an edit
        const double OrientedArea = 100;
        // vertices per position (SharedPositionsTouch)
        Dictionary<Vector3d, List<int>> atPosition;
        // per vertex: the smallest id at its position (in atPosition; kept with it by position_add, position_remove)
        int[] canonId;
        // spatial index over the triangles at the last build; triangles changed since are in dirty, with an index
        // of their own (dirtyTree, rebuilt after 256 more changes, see pending)
        TriangleBoxTree tree, dirtyTree;
        List<int> treeTids, dirtyTids;
        // the triangles changed since dirtyTree was built (searched linearly; their boxes in dirtyTree are stale): the
        // tree of the changed triangles is rebuilt when more than 256 of them are pending, not after every edit (the
        // changed triangles stay below max(1024, n / 16) until the main tree is rebuilt, so the rebuilds of the small
        // tree cost about n^2 / 2^17 box operations per main rebuild of n log n)
        readonly List<int> pending = new List<int>();
        readonly HashSet<int> pendingSet = new HashSet<int>();
        // the boxes of the pending triangles (6 doubles each, in the order of pending; nothing meaningful for an entry
        // that is no triangle), kept from query to query: near compared 100 and more of them per query, each computed
        // from the mesh again, although the mesh changes only once per accepted edit and a query is asked 8 to 36 times
        // per edit (docs/research/ROUNDING_COST_2026-11.md section 6). They are those of the mesh as long as version is
        // the one of their computation: every change of a triangle's corners or positions, and every entry added to
        // pending, comes with a mark_dirty before the next query (set_vertex's callers, the flip, every appended
        // triangle), which raises version. A triangle that is only removed raises nothing: the query asks IsTriangle
        // itself, as before. Where near clears pending (the rebuild of dirtyTree) version stays, and the boxes are not
        // read while pending is empty. version never goes back, also not from one Apply to the next
        double[] pendingBox = new double[0];
        long pendingBoxVersion = -1;
        // for tests: the computations of pendingBox and the queries that read it in the last Apply
        internal long PendingBoxRefreshes, PendingBoxQueries;
        // for tests: near on this thread computes the boxes of the pending triangles from the mesh in every query (the
        // reference of pendingBox: the results must be the same)
        [ThreadStatic] internal static bool PendingBoxesFromMeshOnThisThread;
        bool pendingFromMesh;
        // the box tree's hits of a query in near (reused)
        readonly List<int> hits = new List<int>();
        // for tests: the pairs of the full pair searches of the last Apply that the separating axes took from the pair test (outside check mode
        // without those that query_group_triangle never found); only of the searches with ExactVertexF, the others don't count them (LastSharedSearchAxes)
        internal long AxisApartPairs;
        // for tests: Apply on this thread tests every box pair of a full pair search (no separating axes: the reference,
        // the results must be the same)
        [ThreadStatic] internal static bool NoSeparatingAxesOnThisThread;
        bool useAxes = true;
        // a full pair search over more triangles than this takes no separating axes (20 doubles per triangle in one
        // array; the search then tests every box pair, as before). The limit keeps the array at 1 GiB (int.MaxValue / 16
        // doubles), below every runtime's limit for one object (2 GB on .NET Framework, Array.MaxLength on .NET Core) and
        // below int offsets, so that above it the search is the same on all runtimes
        internal const int DefaultMaxAxesTriangles = (int.MaxValue / 16) / TriangleSeparatingAxes.Stride;
        // for tests: a lower limit for Apply on this thread (0: the default)
        [ThreadStatic] internal static int MaxAxesTrianglesOnThisThread;
        static int max_axes_triangles() { return MaxAxesTrianglesOnThisThread > 0 ? MaxAxesTrianglesOnThisThread : DefaultMaxAxesTriangles; }
        // for tests: the queries of near compared with a scan (CheckOnThisThread)
        internal long NearChecks;
        // for tests: the builds of the tree of the changed triangles in the last Apply
        internal int DirtyTreeBuilds;
        // for tests: the most triangles near scanned linearly in one query (the rebuild threshold, 256)
        internal int MaxPendingScanned;
        HashSet<int> dirty = new HashSet<int>();
        // the intersecting pairs of the last intersecting_pairs, and the triangles changed or removed since (null:
        // not computed for the current mesh)
        List<Index2i> lastPairs;
        HashSet<int> pairsStale = new HashSet<int>();

        // for tests: Apply on this thread checks the incremental intersecting pairs against a full search, and the
        // canonical ids against the dictionary (InvalidOperationException if they differ), and compares every
        // decision of the projection filter in intersects with the exact test
        [ThreadStatic] internal static bool CheckOnThisThread;
        // for tests: no joint search on this thread (JointSearch of the instances made by the boolean, which a test cannot set)
        [ThreadStatic] internal static bool NoJointSearchOnThisThread;
        // for tests: Apply without the conflict stage (ConflictSearch) on this thread
        [ThreadStatic] internal static bool NoConflictSearchOnThisThread;
        // for tests: the rounds of the joint stage that are left out on this thread, bit r for round r (search_pairs; 6: the extension, 2: the pairs with
        // a fixed corner, 4: the free pairs with two levels)
        [ThreadStatic] internal static int SkipJointRoundsOnThisThread;
        bool check;
        // the vertices at their exact position (ExactMeshBoolean: the input points of the result), or null: the full search
        // skips the pairs of two triangles that existed at the start with three such vertices and have not changed since
        // (the exact arrangement already resolved them, docs/internal/design/ROUNDING_EXACT_PAIRS.md); used with
        // SharedPositionsTouch only, and by the next Apply only (it is cleared there). The caller's promise holds
        // at the start of that Apply: such a vertex is at its exact point (an input point at its input double, not rounded
        // or snapped); a vertex the repair moves (set_vertex, the one place that writes positions) takes its triangles
        // out of the set
        internal Func<int, bool> ExactVertexF = null;
        // vertices whose incident triangles are certified non-intersecting with each other (including no shared-position
        // coincidences) by a preceding clean rounding pass, e.g. SeparatedRounding after SeparateTouchingVertices where
        // every vertex at a shared position was placed in the moved set. Works with SharedPositionsTouch == false and
        // enables a local initial scan when the moved triangle set is small. Read once and cleared by Apply().
        internal Func<int, bool> CleanUntouchedVertexF = null;
        // for tests: true iff the last Apply() ran the local non-exact initial scan instead of building a full-mesh BVH
        internal bool UsedLocalNonExactScan { get; private set; }
        // for tests and the A/B of the benchmark: the local first search only with CleanUntouchedVertexF, as before the boolean path used it
        [ThreadStatic] internal static bool NoLocalFirstSearchOnThisThread;
        // per triangle id: its vertices at the start if it is such a triangle (else -1), cleared by mark_dirty
        Index3i[] exactAtStart;
        // for tests: the triangles whose queries the last full searches skipped
        internal long SkippedExactQueries;
        // for tests: the searches of intersecting_pairs in the last Apply (full, incremental, none: the mesh unchanged)
        internal int FullPairSearches, IncrementalPairSearches, UnchangedPairSearches;
        [ThreadStatic] internal static bool DisableFastFlaggedInvertedOnThisThread;
        internal int FastFlaggedInvertedCalls;
        /// <summary> minimum vertex degree in the mesh to activate hub-star decomposition in intersecting_pairs_all (#2230 Step 1) </summary>
        internal const int DefaultHubDegree = 64;
        [ThreadStatic] internal static bool DisableHubJoinOnThisThread;
        [ThreadStatic] internal static int HubDegreeOverrideOnThisThread;
        // for tests: hub vertices and fallback all-pair stars handled in the last full pair search that used hubs
        internal int LastFullSearchHubs, LastFullSearchStarsAllPairs;
        // for tests: the triangles that got separating axes in the last search shared with MeshRepairMetrics
        internal int LastSharedSearchAxes;
        // for tests: the passes go on proposing edits past the effort limit, as before the stop (every one is rejected at
        // the limit, so the mesh is the same; only SmallestRejectedDrift can be smaller)
        internal bool ProposePastTheLimit;
        // for tests: the proposals within the bound that reached improves after the limit, in the last Apply (0 with the stop)
        internal long ProposalsPastTheLimit;
        // the effort limit is reached: improves rejects every edit from here on (evaluations and pairTests only grow), so
        // no edit is proposed any more (the proposals, 20 to 26 million moves on rotated Thingi10K results that reach the
        // limit, were up to three quarters of the rounding time, docs/design/SNAP_ROUNDING_3D.md section 5.5)
        bool stopped { get { return EvaluationLimitReached && ProposePastTheLimit == false; } }
        // for tests (with CheckOnThisThread): the pair tests of the last Apply, and those the projection filter decided
        // (each compared with the exact test), and the threads they ran on
        internal long PairTestsChecked, FilterDecisions;
        System.Collections.Concurrent.ConcurrentDictionary<int, bool> checkedThreads = new System.Collections.Concurrent.ConcurrentDictionary<int, bool>();
        internal int CheckedThreads { get { return checkedThreads.Count; } }
        // applied edits so far (a version of the mesh)
        long version;
        // vertices of applied edits
        HashSet<int> touched = new HashSet<int>();
        // vertices of the triangles changed in the current pass
        HashSet<int> changed = new HashSet<int>();
        // boundary vertices at the start and their positions, the boundary edges at the start (as vertex pairs,
        // the smaller id first), and the vertex a slid vertex was moved towards
        Dictionary<int, Vector3d> inputBoundary = new Dictionary<int, Vector3d>();
        HashSet<Index2i> inputBoundaryEdges = new HashSet<Index2i>();
        Dictionary<int, int> slidTowards = new Dictionary<int, int>();

        // the supported range (class comment): the largest coordinate magnitude in [2^-200, 2^200] (about 6e-61 to 2e60), no subnormal coordinate
        static bool coordinates_in_range(DMesh3 mesh)
        {
            // (per block of triangle ids: a subnormal coordinate, and the largest magnitude; the largest of the blocks'
            // is the largest of all, exact in any order, so the answer is that of a serial scan)
            int blocks = triangle_blocks(mesh);
            var maxOf = new double[blocks];
            var subnormalIn = new bool[blocks];
            gParallel.ForRange(blocks, (b) => {
                double max = 0;
                int end = Math.Min(mesh.MaxTriangleID, (b + 1) * TriangleBlock);
                for (int tid = b * TriangleBlock; tid < end; ++tid) {
                    if (mesh.IsTriangle(tid) == false)
                        continue;
                    Index3i tv = mesh.GetTriangle(tid);
                    for (int k = 0; k < 3; ++k) {
                        Vector3d p = mesh.GetVertex(tv[k]);
                        for (int c = 0; c < 3; ++c) {
                            double a = Math.Abs(p[c]);
                            if (a != 0 && a < 2.2250738585072014e-308) {
                                subnormalIn[b] = true;
                                return;
                            }
                            if (a > max) max = a;
                        }
                    }
                }
                maxOf[b] = max;
            });
            double most = 0;
            for (int b = 0; b < blocks; ++b) {
                if (subnormalIn[b])
                    return false;
                if (maxOf[b] > most) most = maxOf[b];
            }
            return most == 0 || (most >= 6.2230152778611417e-61 && most <= 1.6069380442589903e60);       // (all zero: degenerate, not a range matter)
        }

        // the per-triangle scans run over blocks of this many triangle ids in parallel; each block writes only its own
        // ids' slots or its own entry, and the results are combined serially in block order (no floating-point
        // reduction across threads: the combined values are flags and a largest magnitude, exact in any order)
        const int TriangleBlock = 4096;

        static int triangle_blocks(DMesh3 mesh)
        {
            return (mesh.MaxTriangleID + TriangleBlock - 1) / TriangleBlock;
        }

        // body(tid) for every triangle id of the mesh, in parallel over blocks of ids; body may write only the slots of
        // its own id
        static void for_triangles(DMesh3 mesh, Action<int> body)
        {
            // (one block: in this thread, without starting a parallel loop)
            if (triangle_blocks(mesh) <= 1) {
                for (int tid = 0; tid < mesh.MaxTriangleID; ++tid)
                    if (mesh.IsTriangle(tid))
                        body(tid);
                return;
            }
            gParallel.ForRange(triangle_blocks(mesh), (b) => {
                int end = Math.Min(mesh.MaxTriangleID, (b + 1) * TriangleBlock);
                for (int tid = b * TriangleBlock; tid < end; ++tid)
                    if (mesh.IsTriangle(tid))
                        body(tid);
            });
        }

        /// <summary> one component of the mesh as Apply found it, see RecordComponents </summary>
        internal sealed class ComponentRecord
        {
            /// <summary> no boundary edge </summary>
            public bool Closed;
            /// <summary> its signed volume (about its first vertex), its area, the diagonal of its box and its largest absolute coordinate </summary>
            public double Volume, Area, Diagonal, Largest;
        }
        /// <summary>
        /// Off by default (nothing is recorded: Apply is as without it). On: Apply records, before the first edit, every component of the mesh
        /// (ComponentsBefore, in the order of connected_components) and per vertex the index of the component it was in (ComponentOfVertexBefore: -1 none,
        /// -2 more than one, where two components touch). The edits add no vertex and stay within a component, so a component after the repair is named
        /// by its vertices; SolidBooleanPipeline RoundingVolume compares the volume of each part before and after
        /// </summary>
        internal bool RecordComponents = RecordComponentsOfNewRepairs;
        // (set by SolidBooleanPipeline around the boolean that it runs on this thread, which creates its repair itself: the repairs created on this thread record)
        [ThreadStatic] internal static bool RecordComponentsOfNewRepairs;
        internal List<ComponentRecord> ComponentsBefore;
        internal int[] ComponentOfVertexBefore;

        void record_components()
        {
            ComponentOfVertexBefore = new int[Mesh.MaxVertexID];
            for (int v = 0; v < ComponentOfVertexBefore.Length; ++v)
                ComponentOfVertexBefore[v] = -1;
            ComponentsBefore = new List<ComponentRecord>();
            foreach (List<int> comp in connected_components(Mesh)) {
                Vector3d o = Mesh.GetVertex(Mesh.GetTriangle(comp[0]).a);
                var r = new ComponentRecord() { Closed = true };
                var box = AxisAlignedBox3d.Empty;
                double v6 = 0, a2 = 0;
                int id = ComponentsBefore.Count;
                foreach (int t in comp) {
                    Index3i tv = Mesh.GetTriangle(t), te = Mesh.GetTriEdges(t);
                    Vector3d pa = Mesh.GetVertex(tv.a), pb = Mesh.GetVertex(tv.b), pc = Mesh.GetVertex(tv.c);
                    v6 += (pa - o).Dot((pb - o).Cross(pc - o));
                    a2 += (pb - pa).Cross(pc - pa).Length;
                    box.Contain(pa); box.Contain(pb); box.Contain(pc);
                    r.Largest = Math.Max(r.Largest, Math.Max(pa.MaxAbs, Math.Max(pb.MaxAbs, pc.MaxAbs)));
                    r.Closed &= Mesh.IsBoundaryEdge(te.a) == false && Mesh.IsBoundaryEdge(te.b) == false && Mesh.IsBoundaryEdge(te.c) == false;
                    for (int k = 0; k < 3; ++k)
                        ComponentOfVertexBefore[tv[k]] = (ComponentOfVertexBefore[tv[k]] == -1 || ComponentOfVertexBefore[tv[k]] == id) ? id : -2;
                }
                r.Volume = v6 / 6; r.Area = a2 / 2; r.Diagonal = box.DiagonalLength;
                ComponentsBefore.Add(r);
            }
        }

        /// <summary> repair (see class comment); returns IsClean </summary>
        public bool Apply()
        {
            // (about the centre of the box of the triangles at the start: the sum over the triangles cancels far from the origin
            // otherwise, and the difference of the two volumes is what the caller reads; with coordinates that are not finite the
            // volumes are not either. The volume after is that of the mesh as Apply leaves it, also where a check throws)
            Vector3d centre = triangle_bounds().Center;
            VolumeBefore = signed_volume(centre);
            ComponentsBefore = null;
            ComponentOfVertexBefore = null;
            if (RecordComponents)
                record_components();
            try {
                return apply();
            } finally {
                VolumeAfter = signed_volume(centre);
            }
        }

        // the box of all triangles (gs.MeshRepairMetrics.TriangleBounds), per block of triangle ids in parallel and the blocks' boxes
        // joined in block order: a box is a min and a max per axis, exact in any order, so the box is that of the serial scan
        internal AxisAlignedBox3d triangle_bounds()
        {
            int blocks = triangle_blocks(Mesh);
            if (blocks <= 1)
                return gs.MeshRepairMetrics.TriangleBounds(Mesh);
            var boxes = new AxisAlignedBox3d[blocks];
            gParallel.ForRange(blocks, (b) => {
                var box = AxisAlignedBox3d.Empty;
                int end = Math.Min(Mesh.MaxTriangleID, (b + 1) * TriangleBlock);
                for (int tid = b * TriangleBlock; tid < end; ++tid)
                    if (Mesh.IsTriangle(tid))
                        box.Contain(Mesh.GetTriBounds(tid));
                boxes[b] = box;
            });
            var all = AxisAlignedBox3d.Empty;
            for (int b = 0; b < blocks; ++b)
                all.Contain(boxes[b]);
            return all;
        }

        // the signed volume of the mesh about c (the volume enclosed, for a closed, outward oriented mesh): the terms of
        // MeshMeasurements.VolumeArea (N.x (x0 + x1 + x2) per triangle, N the cross product of its edges from the first corner), summed
        // in the order of the triangle ids within fixed blocks of VolumeBlock ids, the blocks in parallel and added in block order, then
        // divided by 6. The blocks do not depend on the threads, so the bits do not either; a mesh within one block (triangle ids below
        // VolumeBlock) gives VolumeArea's bits (B2 lever R5)
        internal double signed_volume(Vector3d c)
        {
            int nt = Mesh.MaxTriangleID;
            int nb = (nt + VolumeBlock - 1) / VolumeBlock;
            if (nb <= 1)
                return volume_block(c, 0, nt) * (1.0 / 6.0);
            var sums = new double[nb];
            // (below VolumeParallelFrom blocks the blocks run one after the other: the same blocks, so the same bits, without the
            // cost of the parallel loop, which is larger there than the sum)
            if (nb < VolumeParallelFrom) {
                for (int b = 0; b < nb; ++b)
                    sums[b] = volume_block(c, b * VolumeBlock, Math.Min(nt, (b + 1) * VolumeBlock));
            } else {
                gParallel.ForRange(nb, (b) => { sums[b] = volume_block(c, b * VolumeBlock, Math.Min(nt, (b + 1) * VolumeBlock)); });
            }
            double total = 0;
            for (int b = 0; b < nb; ++b)
                total += sums[b];
            return total * (1.0 / 6.0);
        }
        internal const int VolumeBlock = 16384;
        // blocks from which they are summed in parallel (tests may lower it: the bits do not depend on it)
        internal int VolumeParallelFrom = DefaultVolumeParallelFrom;
        internal const int DefaultVolumeParallelFrom = 2;

        // the sum of VolumeArea's terms over the triangle ids [from, to), in id order
        [MethodImpl(JitHints.Optimize)]
        double volume_block(Vector3d c, int from, int to)
        {
            double sum = 0;
            for (int t = from; t < to; ++t) {
                if (Mesh.IsTriangle(t) == false)
                    continue;
                Index3i tri = Mesh.GetTriangle(t);
                Vector3d v0 = Mesh.GetVertex(tri.a) - c, v1 = Mesh.GetVertex(tri.b) - c, v2 = Mesh.GetVertex(tri.c) - c;
                Vector3d n = (v1 - v0).Cross(v2 - v0);
                double tmp0 = v0.x + v1.x;
                sum += n.x * (tmp0 + v2.x);
            }
            return sum;
        }

        [MethodImpl(JitHints.Optimize)]
        bool apply()
        {
            ZeroAreaLockedFlips = 0; ZeroLengthEdgesMerged = 0; FoldEditsRejected = 0;
            Collapses = Flips = Moves = Zips = StripZips = VertexRemovals = RemovedComponents = RemovedTriangles = KeptWhenEmptied = PartJumpsRefused = 0;
            EarlyRemovedAllDoomed = false;
            LastFullSearchHubs = LastFullSearchStarsAllPairs = LastSharedSearchAxes = 0;
            FastFlaggedInvertedCalls = 0;
            RemovedComponentInfos = new List<RemovedComponentInfo>();
            RemovedResolvable = 0;
            relativeDegenerateArea = relative_degenerate_area();
            MeasuredBefore = -1;
            beforeOfVertex = null;
            befores = null;
            MeasurementDue = measureDue = false;
            drop_snapshot();
            checkBefores = null;
            checkBeforeOfVertex = null;
            eagerSetup = EagerSetupOnThisThread;
            LockedContractions = RuleLockedContractions = 0;
            FollowStageRan = followRuleLocks = false;
            NeutralContractions = 0;
            lastAcceptWasNeutral = false;
            RuleLocksReroutedThroughFixed = RuleLocksReroutedThroughOther = 0;
            PositionSearchMoves = 0;
            JointMoves = 0;
            JointMovesWithFixedCorner = 0;
            JointSearchProposals = 0;
            ConflictMoves = 0;
            ConflictSearchProposals = 0;
            JointSampleRepairs = JointSampleMoves = PointWalkRepairs = 0;
            OpenEdgePairTests = 0;
            SmallerMoves = 0;
            SmallestMovePairTests = 0;
            openEdgesLeft = openEdgesTried = false;
            PointTrianglesRemoved = 0;
            JointSampleProposals = 0;
            JointSampleLastTry = -1;
            InitialCrossedContacts = RemainingCrossedContacts = CrossedAtOpenParts = ContactOrderMoves = 0;
            SheetsMayCross = false;
            JointProbes = 0;
            PositionSearchProposals = 0;
            MaxDrift = 0;
            MeasuredDriftRounds = 0;
            MeasuredDriftParts = 0;
            MeasuredDriftScanned = 0;
            MeasuredDriftStopped = false;
            removedFrom.Clear();
            keepSnapshot = false;
            refAnchor = new Vector3d[3 * Mesh.MaxTriangleID];
            refCarry = new double[Mesh.MaxTriangleID];
            for_triangles(Mesh, (t) => {
                Index3i tv = Mesh.GetTriangle(t);
                refAnchor[3 * t] = Mesh.GetVertex(tv.a); refAnchor[3 * t + 1] = Mesh.GetVertex(tv.b); refAnchor[3 * t + 2] = Mesh.GetVertex(tv.c);
            });
            ghostsAt = new Dictionary<int, List<Ghost>>();
            GhostsMade = GhostsLost = 0;
            touched.Clear();
            inputBoundary.Clear();
            inputBoundaryEdges.Clear();
            slidTowards.Clear();
            foreach (int eid in Mesh.BoundaryEdgeIndices()) {
                Index2i ev = Mesh.GetEdgeV(eid);
                inputBoundaryEdges.Add(new Index2i(Math.Min(ev.a, ev.b), Math.Max(ev.a, ev.b)));
                inputBoundary[ev.a] = Mesh.GetVertex(ev.a);
                inputBoundary[ev.b] = Mesh.GetVertex(ev.b);
            }
            changed.Clear();
            // (diagnostics, #1047: off unless asked for; read only)
            diag = CollectDiagnostics || DiagnosticsOnThisThread ? new RepairDiagnostics() : null;
            Diagnostics = diag;
            diagRec = null;
            largestDiagonal = double.NaN;
            degenerateUsesAllBox = false;
            degenerateAreaSize = double.NaN;
            SmallestRejectedDrift = double.PositiveInfinity;
            RemainingDefectAt = Vector3d.Zero;
            RemainingDefectLocated = false;
            scaleDisparityLocated = false;
            anyCoarse = false;
            ScaleDisparity = 0;
            ScaleNotFinite = false;
            OutsideRange = false;
            InitialFalseContacts = RemainingFalseContacts = 0;
            EvaluationLimitReached = false;
            StoppedByPairTests = CornerStageStopped = false;
            pairBudget = MaxPairTests;      // (until the defects are counted; also where Apply returns before)
            evaluations = maxEvaluations = 0;      // (maxEvaluations too: an early return below leaves no limit of an earlier Apply, #1489)
            reset_effort();
            useFarPairs = NoFarPairsOnThisThread == false && LegacyEffortOnThisThread == false;
            // (the partner lists hold for no mesh yet: the caller may have changed it since the last Apply)
            partners.Clear();
            partnersAt = -1;
            recordPending = false;
            usePartners = NoPartnerListsOnThisThread == false;
            PartnerOldSides = LoopOldSides = CachedAccepts = 0;
            // (the axes of the hubs and the cached ranges hold for this Apply's mesh only)
            hubBasis.Clear();
            for (int k = 0; k < rangeHub.Length; ++k)
                rangeHub[k] = -1;
            useStarFilter = NoStarFilterOnThisThread == false;
            StarSkippedPairs = 0;
            useAddedStar = NoAddedStarOnThisThread == false;
            useOldPartnersFirst = NoOldPartnersFirstOnThisThread == false;
            useTieExit = NoTieExitOnThisThread == false;
            StarSkippedAddedPairs = 0;
            useHubBatch = NoHubBatchOnThisThread == false;
            HubBatchEvaluations = HubBatchQueries = HubBatchSkippedStar = HubBatchTwoHubQueries = 0;
            legacyEffort = LegacyEffortOnThisThread;
            useHubIndex = NoHubIndexOnThisThread == false && legacyEffort == false;
            testLog = TestLogOnThisThread;
            effortLog = EffortLogOnThisThread;
            dirtyTreeLog = DirtyTreeLogOnThisThread;
            HubIndexQueries = HubIndexFallbacks = HubIndexSorts = HubIndexRestBuilds = 0;
            Array.Clear(HubIndexFallbackReasons, 0, HubIndexFallbackReasons.Length);
            StarTakenNeighbours = 0;
            restIndex = null;
            starIndex.Clear();
            hubIndexBuilt = false;
            // (the hubs of this Apply, for the order of the new side's tests: the mesh as the caller handed it over)
            hubAtStart = hub_vertices();
            useCanonicalOrder = NoCanonicalOrderOnThisThread == false;
            CanonicalOrderQueries = hubQueries = 0;
            if (SharedPositionsTouch == false)
                atPosition = null;
            // the exact vertices: read once and cleared, also where this Apply returns early (the promise holds for the
            // mesh as the caller handed it over: this Apply may move such vertices, and the mesh may be changed before
            // another Apply, which then searches every pair); only with SharedPositionsTouch (without it the full search
            // reports vertices of one exact point at one position, duplicated where the solid touches itself, as
            // intersecting, which the lemma does not cover)
            Func<int, bool> cleanUntouchedF = CleanUntouchedVertexF;
            CleanUntouchedVertexF = null;
            Func<int, bool> exactF = cleanUntouchedF ?? (SharedPositionsTouch ? ExactVertexF : null);
            ExactVertexF = null;
            exactAtStart = null;
            UsedLocalNonExactScan = false;
            tree = null;
            if (Mesh.TriangleCount == 0) {
                InitialIntersections = InitialDegenerate = RemainingIntersections = RemainingDegenerate = 0;
                return true;
            }
            component_scales();
            // a vertex of a triangle that is not finite (NaN or infinite): nothing to repair or to certify; the exact
            // filters would throw an ArgumentException (or an AggregateException of it), so report ScaleNotFinite, as
            // for an extent that overflows (component_scales has set it and the size) (QA 2.0 T1 finding R27)
            // (per block: one flag)
            var notFiniteIn = new bool[triangle_blocks(Mesh)];
            for_triangles(Mesh, (tid) => {
                Index3i tv = Mesh.GetTriangle(tid);
                if (Mesh.GetVertex(tv.a).IsFinite == false || Mesh.GetVertex(tv.b).IsFinite == false || Mesh.GetVertex(tv.c).IsFinite == false)
                    notFiniteIn[tid / TriangleBlock] = true;
            });
            if (Array.IndexOf(notFiniteIn, true) >= 0) {
                InitialIntersections = InitialDegenerate = RemainingIntersections = RemainingDegenerate = 0;
                ScaleNotFinite = true;
                return false;
            }
            // the supported range (class comment): outside it the tolerances (absolute parts, squares of tiny lengths) are meaningless
            if (coordinates_in_range(Mesh) == false) {
                InitialIntersections = InitialDegenerate = RemainingIntersections = RemainingDegenerate = 0;
                OutsideRange = true;
                return false;
            }
            if (SharedPositionsTouch)
                index_positions();
            SkippedExactQueries = 0;
            ClearlyKeptSkipped = ClearlyKeptTested = 0;
            List<int> localNonExactTids = null;
            if (exactF != null) {
                exactAtStart = new Index3i[Mesh.MaxTriangleID];
                // (the boolean's rounding too: its exact triangles are the ones ExactVertexF certifies, and the search skips exactly their
                // pairs, so the local search finds the same pairs, without a tree of all triangles)
                bool collectLocal = Script == null && (cleanUntouchedF != null || NoLocalFirstSearchOnThisThread == false);
                // (the boolean path has no absolute cap: its non-exact triangles are those along the intersection curve, thousands on a large
                // result, and the local search costs one pass over the boxes of all triangles whatever their number)
                int localCap = collectLocal ? (cleanUntouchedF != null ? Math.Min(LocalScanMaxTriangles, (Mesh.TriangleCount - 1) / LocalScanMinRatio) : (Mesh.TriangleCount - 1) / LocalScanMinRatio) : 0;
                if (localCap > 0)
                    localNonExactTids = new List<int>();
                // (per block of triangle ids in parallel, each block into its own slots of exactAtStart and its own list of the non-exact
                // triangles, which are joined in block order, so in triangle order: the same list as one serial scan makes, and none where
                // there are more than localCap of them. The delegates are lookups in arrays that are not written)
                int exactBlocks = triangle_blocks(Mesh);
                var nonExactIn = localNonExactTids != null ? new List<int>[exactBlocks] : null;
                Action<int> flagBlock = (b) => {
                    int end = Math.Min(Mesh.MaxTriangleID, (b + 1) * TriangleBlock);
                    List<int> mine = null;
                    for (int tid = b * TriangleBlock; tid < end; ++tid) {
                        if (Mesh.IsTriangle(tid) == false)
                            continue;
                        Index3i tv = Mesh.GetTriangle(tid);
                        if (exactF(tv.a) && exactF(tv.b) && exactF(tv.c)) {
                            exactAtStart[tid] = tv;
                        } else {
                            exactAtStart[tid] = new Index3i(-1, -1, -1);
                            if (nonExactIn != null && (mine == null || mine.Count <= localCap)) {
                                if (mine == null) mine = new List<int>();
                                mine.Add(tid);
                            }
                        }
                    }
                    if (nonExactIn != null)
                        nonExactIn[b] = mine;
                };
                if (exactBlocks <= 1) {
                    if (exactBlocks == 1)
                        flagBlock(0);
                } else {
                    gParallel.ForRange(exactBlocks, flagBlock);
                }
                if (nonExactIn != null) {
                    int total = 0;
                    foreach (List<int> l in nonExactIn)
                        if (l != null)
                            total += l.Count;
                    if (total > localCap) {
                        localNonExactTids = null;
                    } else {
                        foreach (List<int> l in nonExactIn)
                            if (l != null)
                                localNonExactTids.AddRange(l);
                    }
                }
            }
            if (localNonExactTids == null)
                rebuild_tree();
            lastPairs = null;
            check = CheckOnThisThread;
            useAxes = NoSeparatingAxesOnThisThread == false;
            NearChecks = 0;
            AxisApartPairs = 0;
            PendingBoxRefreshes = PendingBoxQueries = 0;
            pendingFromMesh = PendingBoxesFromMeshOnThisThread;
            DirtyTreeBuilds = 0;
            MaxPendingScanned = 0;
            FullPairSearches = IncrementalPairSearches = UnchangedPairSearches = KeptTreeSearches = 0;
            ProposalsPastTheLimit = 0;
            PairTestsChecked = FilterDecisions = 0;
            checkedThreads.Clear();
            if (Script != null) {
                // (the defects are not counted: the result is not claimed clean)
                keepSnapshot = NoMeasuredDriftOnThisThread == false;
                run_script();
                keepSnapshot = false;
                drop_snapshot();
                return false;
            }

            List<Index2i> pairs = localNonExactTids != null ? intersecting_pairs_local(localNonExactTids) : intersecting_pairs();
            List<int> bad = degenerate_triangles();
            InitialIntersections = pairs.Count;
            InitialDegenerate = bad.Count;
            evaluations = 0;
            reset_effort();
            if (PointIdF != null && atPosition != null)
                InitialFalseContacts = false_contacts().Count;
            if (tree == null && (pairs.Count > 0 || bad.Count > 0 || InitialFalseContacts > 0 || anyCoarse))
                rebuild_tree();
            // (the contacts the rounding made are defects of their own: they count into the budget)
            maxEvaluations = 10000 + (long)MaxEvaluationsPerDefect * (pairs.Count + bad.Count + InitialFalseContacts);
            long initialDefects = pairs.Count + bad.Count + InitialFalseContacts;
            pairBudget = part_pair_budget(pairs, bad);
            // (an edit without them, eg of a crossed contact or a misplaced part, needs no way back)
            if (initialDefects > 0 || anyCoarse)
                BeforeEdits?.Invoke();
            // (#1216) the closed components that may be removed as tiny or thin, measured before the first edit; only where an
            // edit can follow (a defect, or coarse coordinates: remove_contact_vertices)
            if (RemoveTinyComponents && FixedHard == false && (pairs.Count > 0 || bad.Count > 0 || InitialFalseContacts > 0 || anyCoarse))
                measure_due();
            // (the mesh at the start, for the measured drift: taken with the first edit, like the measurement's)
            keepSnapshot = NoMeasuredDriftOnThisThread == false && (pairs.Count > 0 || bad.Count > 0);
            // (#2478, lever 1 variant 1A): if every component is already a closed sub-resolution shell that remove_tiny_components
            // is guaranteed to remove with Resolvable == false regardless of any edits, go straight to the removal without burning
            // repair_passes / position_search effort on doomed components (skip when MaxPasses == 0: no passes run anyway)
            if (NoEarlyDoomedExitOnThisThread == false && SearchWithoutPasses == false && MaxPasses > 0 && all_components_doomed(bad, pairs)) {
                EarlyRemovedAllDoomed = true;
            } else {
                repair_passes(ref pairs, ref bad);
                // contacts the rounding made: separated where a tiny move of one of their vertices adds no defect (and the
                // passes again where the moves changed the mesh)
                if (InitialFalseContacts > 0 && EvaluationLimitReached == false && separate_false_contacts() > 0) {
                    bad = degenerate_triangles();
                    pairs = intersecting_pairs();
                    repair_passes(ref pairs, ref bad);
                }
                // vertices that the rounding put onto the position of another (they touch: SharedPositionsTouch takes them as
                // shared, MeshRobustRepair.NotCleanReason as intersecting): a vertex of valence 3 there is removed, if the
                // result improves. Only where the coordinates are coarse (the ulp term of the bound is active): elsewhere
                // such contacts are where solids touch (ExactMeshBoolean)
                if (anyCoarse && atPosition != null && EvaluationLimitReached == false && remove_contact_vertices() > 0) {
                    // (and the passes again where the removals changed the mesh)
                    bad = degenerate_triangles();
                    pairs = intersecting_pairs();
                    repair_passes(ref pairs, ref bad);
                }
                // what the passes leave: for each defect, a corner moved to one of a fixed set of positions within the drift
                // that is left at it (position_search), and the passes again where the moves changed the mesh; until a
                // search accepts nothing. It ends: every accepted move lowers the number of defects (improves), and no edit
                // of the passes raises it
                // (not with MaxPasses 0, which repairs nothing)
                for (int round = 0; round < MaxSearchRounds && MaxPasses > 0 && (bad.Count > 0 || pairs.Count > 0) && stopped == false && position_search(bad, pairs) > 0; ++round) {
                    bad = degenerate_triangles();
                    pairs = intersecting_pairs();
                    repair_passes(ref pairs, ref bad);
                }
                // RuleLocksFollow: what is left, once more with the rule locks following the contractions (only here, so that a
                // result that is clean without it is the same as without it)
                if (RuleLocksFollow && RuleLockedEdges != null && MaxPasses > 0 && (bad.Count > 0 || pairs.Count > 0) && stopped == false) {
                    FollowStageRan = followRuleLocks = true;
                    if (StageMaxEvaluationsPerDefect > MaxEvaluationsPerDefect)
                        maxEvaluations = 10000 + (long)StageMaxEvaluationsPerDefect * initialDefects;
                    repair_passes(ref pairs, ref bad);
                    for (int round = 0; round < MaxSearchRounds && (bad.Count > 0 || pairs.Count > 0) && stopped == false && position_search(bad, pairs) > 0; ++round) {
                        bad = degenerate_triangles();
                        pairs = intersecting_pairs();
                        repair_passes(ref pairs, ref bad);
                    }
                    followRuleLocks = false;
                }
            }
            if (check)
                check_all_bounds();
            if (RemoveTinyComponents && FixedHard == false && (bad.Count > 0 || touched.Count > 0) && remove_tiny_components(bad, pairs) > 0) {
                bad = degenerate_triangles();
                if (pairs.Count > 0)
                    pairs = intersecting_pairs();
            }
            // the last resort: what is still degenerate, by a joint move of two corners
            if (JointSearch && NoJointSearchOnThisThread == false && MaxPasses > 0 && bad.Count > 0 && stopped == false) {
                // (no check_all_bounds here: the ghosts of the components removed above are not taken off their lists; every edit of the stage is
                // checked in commit_drift)
                joint_stage(ref pairs, ref bad);
            }
            // the same for the crossings that are left: a corner of one with a corner of the crossing that its move would make instead
            // (and for the contacts the rounding made that no single move separates)
            if (ConflictSearch && NoConflictSearchOnThisThread == false && MaxPasses > 0 && stopped == false
                && (pairs.Count > 0 || (InitialFalseContacts > 0 && false_contacts().Count > 0)))
                conflict_stage(ref pairs, ref bad);
            // what is left even then, once more with the drift around it measured instead of carried
            if (NoMeasuredDriftOnThisThread == false && MaxPasses > 0 && SearchWithoutPasses == false)
                measured_stage(ref pairs, ref bad);
            keepSnapshot = false;
            // last the removal of a corner of valence 3, where its three triangles are nearly one (#2979): no contraction of the needle is within
            // the bound if all its edges are longer, but the surface hardly moves
            if (NoCornerRemovalOnThisThread == false && MaxPasses > 0 && SearchWithoutPasses == false && bad.Count > 0)
                corner_stage(ref pairs, ref bad);
            // and what none of the stages above removes: several vertices around a defect moved at once (MeshRoundingRepairJointSample.cs)
            if (ConflictSearch && NoConflictSearchOnThisThread == false && NoJointSampleOnThisThread == false && MaxPasses > 0 && stopped == false
                && (pairs.Count > 0 || (bad.Count > 0 && (JointSampleDegenerateOnly || (InitialFalseContacts > 0 && false_contacts().Count > 0)))))
                joint_sample_stage(ref pairs, ref bad);
            // the same with whole points, those at open edges too (only where asked for)
            // (every part is thinner than the rounding: no move makes this clean, and one can turn a part inside out, #4715)
            if (KeptWhenEmptied > 0)
                openEdgesLeft = true;
            else if (MovePointsAtOpenEdges && MaxPasses > 0 && atPosition != null && (pairs.Count > 0 || bad.Count > 0 || has_false_contacts()))
                open_edges(ref pairs, ref bad);
            // edges where the solid touches itself with the sheets crossed in the edge: repaired in a result that is clean otherwise, only counted
            // where degenerate triangles are left (a caller can accept those, OnlyResiduesBlock)
            if (PointIdF != null && atPosition != null && pairs.Count == 0 && false_contacts().Count == 0)
                contact_order_stage(bad.Count == 0);
            if (LeaveCrossedToOthers && openEdgesTried == false && crossed_left() > 0)
                openEdgesLeft = true;
            if ((moves_open_edges() || CureCrossedContacts) && MaxPasses > 0 && pairs.Count == 0 && crossed_left() > 0
                && (bad.Count == 0 || (moves_open_edges() == false && CureCrossedBesideDegenerate))) {
                int before = InitialCrossedContacts;
                open_edge_stage(ref pairs, ref bad, true);
                contact_order_stage(false);
                InitialCrossedContacts = before;
            }
            // thin parts on the wrong side of the surface: also where nothing was found to repair, but not where parts still cross
            if (RemoveMisplacedParts && KeepMisplacedPartsOnThisThread == false && pairs.Count == 0 && crossed_left() == 0 && remove_misplaced_parts() > 0)
                bad = degenerate_triangles();
            // if repair moves expanded the bounding-box diagonal, raise the degenerate-area threshold to match
            // MeshRobustRepair.NotCleanReason (never lowering it, and keeping the FarApart guard)
            refresh_degenerate_diagonal(ref pairs, ref bad);
            // (a measurement never asked for: dropped with its copy; with CheckOnThisThread taken now and compared)
            if (check)
                measure_now();
            measureDue = false;
            drop_snapshot();
            // last what no move of points can cure (only where asked for): no vertex moves after it
            if (moves_open_edges() && MaxPasses > 0 && bad.Count > 0 && stopped == false)
                take_out_point_triangles(pairs, bad);
            RemainingIntersections = pairs.Count;
            RemainingDegenerate = bad.Count;
            degenerateLeft = bad;
            List<List<int>> contactsLeft = PointIdF != null && atPosition != null ? false_contacts() : null;
            RemainingFalseContacts = contactsLeft != null ? contactsLeft.Count : 0;
            int at = FirstDefectTriangle(bad, pairs);
            if (at >= 0) {
                RemainingDefectAt = Mesh.GetTriCentroid(at);
                RemainingDefectLocated = true;
            } else if (RemainingFalseContacts > 0) {
                RemainingDefectAt = Mesh.GetVertex(contactsLeft[0][0]);
                RemainingDefectLocated = true;
            } else if (crossed_left() > 0) {
                RemainingDefectAt = crossedContactAt;
                RemainingDefectLocated = true;
            } else if (scaleDisparityLocated) {
                RemainingDefectAt = scaleDisparityAt;
                RemainingDefectLocated = true;
            } else if (RemovedResolvable > 0) {
                foreach (RemovedComponentInfo info in RemovedComponentInfos)
                    if (info.Resolvable) {
                        RemainingDefectAt = info.Bounds.Center;
                        RemainingDefectLocated = true;
                        break;
                    }
            }
            if (diag != null)
                diag_finish(bad, pairs, contactsLeft);
            return IsClean;
        }

        // Keeps the degenerate-area threshold aligned with MeshRobustRepair.NotCleanReason when vertex moves during
        // apply() expand the triangle bounding-box diagonal. Strictly monotone (never lowers degenerateAreaSize) and
        // preserves the FarApart guard and DegenerateAreaDiagonal overrides.
        void refresh_degenerate_diagonal(ref List<Index2i> pairs, ref List<int> bad)
        {
            if (!degenerateUsesAllBox || double.IsNaN(degenerateAreaSize) || double.IsNaN(largestDiagonal))
                return;
            const int MaxDiagRefreshRounds = 2;
            bool anyEdited = false;
            for (int r = 0; r < MaxDiagRefreshRounds; ++r) {
                double finalDiag = triangle_bounds().DiagonalLength;
                if (!(finalDiag > degenerateAreaSize) || !(finalDiag <= FarApart * largestDiagonal))
                    break;
                degenerateAreaSize = finalDiag;
                double eps = relativeDegenerateArea * finalDiag * finalDiag;
                for (int c = 0; c < areaEpsC.Length; ++c)
                    areaEpsC[c] = eps;
                bad = degenerate_triangles();
                if (MaxPasses <= 0 || bad.Count == 0 || stopped)
                    break;
                long editsBefore = (long)Collapses + Flips + Moves + Zips + StripZips + ZeroLengthEdgesMerged + VertexRemovals + PositionSearchMoves + JointMoves + JointSampleMoves + ConflictMoves;
                repair_passes(ref pairs, ref bad);
                for (int round = 0; round < MaxSearchRounds && (bad.Count > 0 || pairs.Count > 0) && stopped == false && position_search(bad, pairs) > 0; ++round) {
                    bad = degenerate_triangles();
                    pairs = intersecting_pairs();
                    repair_passes(ref pairs, ref bad);
                }
                if (JointSearch && NoJointSearchOnThisThread == false && bad.Count > 0 && stopped == false)
                    joint_stage(ref pairs, ref bad);
                if (NoCornerRemovalOnThisThread == false && SearchWithoutPasses == false && bad.Count > 0) {
                    bool cornerStoppedBefore = CornerStageStopped;
                    corner_stage(ref pairs, ref bad);
                    CornerStageStopped |= cornerStoppedBefore;
                }
                if (ConflictSearch && NoConflictSearchOnThisThread == false && NoJointSampleOnThisThread == false && stopped == false
                    && (pairs.Count > 0 || (bad.Count > 0 && (JointSampleDegenerateOnly || (InitialFalseContacts > 0 && false_contacts().Count > 0)))))
                    joint_sample_stage(ref pairs, ref bad);
                long editsAfter = (long)Collapses + Flips + Moves + Zips + StripZips + ZeroLengthEdgesMerged + VertexRemovals + PositionSearchMoves + JointMoves + JointSampleMoves + ConflictMoves;
                if (editsAfter > editsBefore)
                    anyEdited = true;
                else
                    break;
            }
            if (anyEdited && PointIdF != null && atPosition != null && pairs.Count == 0 && false_contacts().Count == 0) {
                int initialCrossedBefore = InitialCrossedContacts;
                contact_order_stage(bad.Count == 0);
                InitialCrossedContacts = initialCrossedBefore;
            }
            // Final sync runs after any edits (including contact_order_stage) so RemainingDegenerate / IsClean never
            // lag behind the final triangle bounds.
            double endDiag = triangle_bounds().DiagonalLength;
            if (endDiag > degenerateAreaSize && endDiag <= FarApart * largestDiagonal) {
                degenerateAreaSize = endDiag;
                double eps = relativeDegenerateArea * endDiag * endDiag;
                for (int c = 0; c < areaEpsC.Length; ++c)
                    areaEpsC[c] = eps;
                bad = degenerate_triangles();
            }
        }


        /// <summary>
        /// the first triangle that is still one among the degenerate triangles, else among the first triangles of the intersecting pairs
        /// (the lists may name a triangle that a later stage removed), or -1: where RemainingDefectAt is taken (#1805)
        /// </summary>
        internal int FirstDefectTriangle(List<int> bad, List<Index2i> pairs)
        {
            foreach (int t in bad)
                if (Mesh.IsTriangle(t))
                    return t;
            foreach (Index2i pr in pairs)
                if (Mesh.IsTriangle(pr.a))
                    return pr.a;
            return -1;
        }

        // the passes over the defects (see Apply), until one changes nothing
        [MethodImpl(JitHints.Optimize)]
        void repair_passes(ref List<Index2i> pairs, ref List<int> bad)
        {
            for (int pass = 0; pass < MaxPasses && SearchWithoutPasses == false && (pairs.Count > 0 || bad.Count > 0); ++pass) {
                int edits = Collapses + Flips + Moves + Zips + ZeroLengthEdgesMerged;
                // after the first pass, only where the mesh changed since (elsewhere the same edits would fail again)
                HashSet<int> retry = (pass > 0) ? changed : null;
                changed = new HashSet<int>();
                // smallest first: their contraction often fixes the larger neighbours too
                if ((OrderVariant & 1) != 0) bad.Sort((x, y) => area(y).CompareTo(area(x)));
                else bad.Sort((x, y) => area(x).CompareTo(area(y)));
                foreach (int t in bad) {
                    if (Mesh.IsTriangle(t) == false || is_bad(t) == false)
                        continue;
                    Index3i tv = Mesh.GetTriangle(t);
                    // (at the effort limit no edit is accepted any more, see stopped)
                    if (stopped)
                        break;
                    if ((retry == null || retry.Contains(tv.a) || retry.Contains(tv.b) || retry.Contains(tv.c))) {
                        if (diag != null) diag_begin(t, -1);
                        fix_degenerate(t);
                        if (diag != null) diag_end();
                    }
                }
                // (no edit adds an intersecting pair: without pairs there are none to find)
                if (pairs.Count > 0) {
                    if (Collapses + Flips + Moves + Zips + ZeroLengthEdgesMerged > edits)
                        pairs = intersecting_pairs();
                    foreach (Index2i p in pairs) {
                        if (stopped)
                            break;
                        if (Mesh.IsTriangle(p.a) && Mesh.IsTriangle(p.b) && intersects(p.a, p.b)) {
                            if (diag != null) diag_begin(p.a, p.b);
                            fix_intersection(p.a, p.b);
                            if (diag != null) diag_end();
                        }
                    }
                    pairs = intersecting_pairs();
                }
                bad = degenerate_triangles();
                if (Collapses + Flips + Moves + Zips + ZeroLengthEdgesMerged == edits || EvaluationLimitReached)
                    break;
            }
        }

        // ---- geometry of the current mesh, or of a proposed edit (one vertex at another position) ----

        int movedV = -1;
        Vector3d movedPos;
        // a second vertex at another position, only for a joint move (try_move_pair): both are the vertices of one edit
        int movedV2 = -1;
        Vector3d movedPos2;
        // the vertex a proposed contraction removes, or -1
        int vanishing = -1;

        Vector3d pos(int v)
        {
            return (v == movedV) ? movedPos : (v == movedV2) ? movedPos2 : Mesh.GetVertex(v);
        }

        Triangle3d triangle(Index3i t)
        {
            return new Triangle3d(pos(t.a), pos(t.b), pos(t.c));
        }

        AxisAlignedBox3d box(Index3i t)
        {
            var b = new AxisAlignedBox3d(pos(t.a));
            b.Contain(pos(t.b)); b.Contain(pos(t.c));
            return b;
        }

        double area(int tid)
        {
            Index3i t = Mesh.GetTriangle(tid);
            return area(t);
        }

        double area(Index3i t)
        {
            Vector3d a = pos(t.a);
            return 0.5 * (pos(t.b) - a).Cross(pos(t.c) - a).Length;
        }


        // ---- edits: proposed as triangles removed and triangles added (and one moved vertex) ----

        readonly List<int> removed = new List<int>();
        readonly List<Index3i> added = new List<Index3i>();
        readonly List<int> addedFrom = new List<int>();     // the removed triangle an added one replaces, or -1
        readonly List<int> scratch = new List<int>();
        // the neighbours of an ordered query that pass the filters, tested in ascending id (reused)
        readonly List<int> toTest = new List<int>();
        bool useCanonicalOrder = true;

        // intersecting pairs and degenerate triangles among the removed triangles and their neighbours, with
        // the current geometry, against the same for the added triangles with the proposed geometry: true if
        // neither count grows and their sum drops, and no added triangle turns over
        long cacheVersion = -1;
        readonly List<int> cacheRemoved = new List<int>();

        // The old side of improves from maintained partner lists (#1630): the intersecting partners of every current
        // non-degenerate triangle, so that the removed triangles' intersections are read, not tested again. On a fan cap
        // every rim collapse removes a wedge whose box meets all n wedges (they all contain the hub), so the old loop made
        // O(n) pair tests per evaluation. Invariant, while partnersAt == meshEdits: partners[t] (absent: empty) is the set
        // of current non-degenerate triangles x != t with intersects(t, x), for every current non-degenerate t; a
        // degenerate or removed triangle has no entry and is in no list. It is set from every pair search
        // (intersecting_pairs: the same pairs, the full search's exact skip and separating axes give the same answers),
        // and kept through every accepted edit from improves' new loop, which on an accept has tested every added
        // triangle against all its box neighbours and the other added triangles (commit_partners). Any other change of
        // the mesh raises meshEdits without it: the lists are then unknown until the next pair search, and improves runs
        // the old loop. The box neighbours are counted as #2478 defines (enumeratedNeighbours: not removed, not star-taken); the
        // exact tests made are fewer, and since #2380 (b2) they are part of the effort (pairTests), so on an input that
        // reaches the budget the stop can come later (SAFE_ROUNDING.md section 5)
        readonly Dictionary<int, List<int>> partners = new Dictionary<int, List<int>>();
        long partnersAt = -1;
        // the accepted edit's intersecting pairs from the new loop: (added index, current triangle id) or (added index,
        // ~other added index); valid for the mesh at recordAt
        readonly List<Index2i> recordPairs = new List<Index2i>();
        bool usePartners = true;
        int addedHub = -1;
        bool useAddedStar = true;

        // The star filter of the new side (#1630, O3a; design note in PR #2378): an added triangle t and a current
        // triangle u that share exactly one vertex id h, a hub (at least MeshRepairMetrics.HubDegree edges), meet beyond h only if
        // their azimuth ranges around an axis through h overlap (MeshStarIntersections, #2230: the ranges are widened by their
        // error bound, so there is no false negative, for any fixed axis). Sharing the id h, they share it canonically, which is
        // what intersects compares; a second shared position puts a common ray into both ranges, so such a pair is tested. h is
        // at the same position for t and u: a vertex the edit moves has all its triangles removed (u is not one of them), and the kept
        // vertex of a contraction onto it, "moved" to its own position, is excluded only if its position changes. The axis of a hub is fixed at its first use in an
        // Apply (its star's area-weighted normal then); the ranges of current triangles are cached per triangle and dropped by
        // mark_dirty and remove_triangle. A wedge whose range is not determined (WIDE) is tested
        readonly Dictionary<int, KeyValuePair<Vector3d, Vector3d>> hubBasis = new Dictionary<int, KeyValuePair<Vector3d, Vector3d>>();
        int[] rangeHub = new int[0];
        double[] rangeLo = new double[0], rangeHi = new double[0];
        bool[] rangeOk = new bool[0];
        bool useStarFilter = true;
        internal readonly long[] CountRejectionRatios = new long[6];
        bool useOldPartnersFirst = true, useTieExit = true;
        readonly List<int> witnesses = new List<int>();
        readonly HashSet<int> witnessSet = new HashSet<int>();
        readonly List<int> witnessNear = new List<int>();
        readonly HashSet<int> witnessNearSet = new HashSet<int>();
        readonly KeySet witnessTested = new KeySet();
        readonly List<Index2i> blockers = new List<Index2i>(BlockersKept), blockersBefore = new List<Index2i>(BlockersKept);
        readonly KeySet blockersNow = new KeySet();
        bool useBlockers = true;

        // the range of the added triangle being tested, for its hub tHub (-1: none computed yet; reset per added triangle)
        int tHub = -1;
        // (for tests) divides the evaluations of corner_stage; whether the last Apply used it up
        internal int CornerEffortDivisor = 1;

        // the 26 directions of the search: the unit vectors along (a, b, c) with a, b, c in -1, 0, 1, not all 0, in the
        // order of a, then b, then c. Fixed axes, no frame of the defect: a 2^k scale keeps them, bit for bit
        internal static readonly Vector3d[] SearchDirections = search_directions();

        // the vertices whose search found no move in this round: each is searched once per round (a corner of several
        // defects, eg of the pairs of one triangle, would fail again on the same mesh; after a move of the search the
        // next round searches them again, so the set is not cleared at a move: clearing it there would be as valid
        // and give another result)
        readonly HashSet<int> searchFailed = new HashSet<int>();

        /// <summary>
        /// the last resort for a degenerate triangle that is left after everything else, the removal of tiny components included: the
        /// joint move of two of its corners (search_pairs); true by default. A result that is without a degenerate triangle without it is
        /// the same with it, bit for bit
        /// </summary>
        public bool JointSearch = true;

        /// <summary>
        /// the evaluations the joint stage may use per degenerate triangle it starts with (the proposals that reach improves; the
        /// evaluations that succeeded took at most 301 in the sample of docs/research/ROUNDING_DEGENERATE_LEFT_2026-11.md section 10, a
        /// pair that failed took 1 872 in the samples: a measurement, not a bound). The stage has its own budget so that it does not use up the one of the repair: it
        /// stops at it, or before the repair's effort limit, without setting EvaluationLimitReached
        /// </summary>
        internal int JointStageEvaluationsPerDefect = 1024;

        // the same for the rounds after the first (JointExtension): a triangle that no round repairs takes about 4 000 to 5 000 proposals in
        // them, the repairs of the sample took at most 3 100 (docs/internal/design/SAFE_ROUNDING.md section 9.1.1)
        internal int JointExtensionEvaluationsPerDefect = 4096;

        // the evaluation count and the pair test count at which the joint stage ends (set by joint_stage)
        // (no end before the first stage that sets one)
        long jointEvaluationsEnd, jointPairTestsEnd = long.MaxValue;
        internal readonly HashSet<long>[] pairFailed = { new HashSet<long>(EdgeKeyComparer.Instance), new HashSet<long>(EdgeKeyComparer.Instance), new HashSet<long>(EdgeKeyComparer.Instance), new HashSet<long>(EdgeKeyComparer.Instance), new HashSet<long>(EdgeKeyComparer.Instance), new HashSet<long>(EdgeKeyComparer.Instance) };

        /// <summary>
        /// whether the joint stage goes on, where the free pairs with one level for both found no move, first with pairs that include a
        /// corner that is_fixed marks (FixedVertexF, where it applies: JointMovesWithFixedCorner; never a hard-fixed one), then with pairs of free corners with two levels.
        /// True by default; false is the stage of before: the result of an input that has no degenerate triangle left without the
        /// extension is the same with it, bit for bit
        /// </summary>
        public bool JointExtension = true;

        // ---- the conflict stage (docs/internal/design/SAFE_ROUNDING.md section 9.2) ----

        /// <summary>
        /// the last resort for a crossing that is left after everything else (#2978: thin sheets of nearly coplanar inputs): a corner u of
        /// the crossing moves together with a corner w of a crossing that the move of u alone would make instead; then, for a crossing or a
        /// degenerate triangle still left, several vertices around it at once (JointSampleRepairs). A clean result is the same with it, bit for bit. False by default (output as before); ExactMeshBoolean sets it from
        /// its RoundingConflictSearch
        /// </summary>
        public bool ConflictSearch = false;

        // the evaluations of the stage: per crossing it starts with, and for all searches that make no move (as JointExtensionWastedProposals)
        internal int ConflictEvaluationsPerDefect = 16384;
        internal long ConflictWastedProposals = 32 * 4096;

        /// <summary> the components that remove_tiny_components decided by clearly_kept alone, and those it tested so (for tests) </summary>
        internal int ClearlyKeptSkipped, ClearlyKeptTested;
        /// <summary> components of at least this many triangles are tested by clearly_kept first (tests may lower it) </summary>
        internal int ClearlyKeptFrom = DefaultClearlyKeptFrom;
        internal const int DefaultClearlyKeptFrom = 4096;
        const int ClearlyKeptBlock = 4096;
        // the relative margin of clearly_kept: two floating-point sums of the same n terms in different orders differ by at most
        // 2 (n - 1) u times the sum of their absolute values, below 1e-7 of it for n below 2^28 (larger components are not tested)
        const double ClearlyKeptMargin = 1e-6;

    }
}
