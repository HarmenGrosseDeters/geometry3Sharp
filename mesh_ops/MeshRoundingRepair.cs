// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;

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
    /// within a factor 2). A thin solid that the edits left as it was stays (docs/internal/research/ROUNDING_THIN_SOLIDS_2026-11.md:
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
    /// still left (JointSearch, JointMoves; docs/internal/research/ROUNDING_DEGENERATE_LEFT_2026-11.md): two of its free corners move together,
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
        /// defect and at most 12.7M to finish clean (docs/internal/research/BOOLEAN_TRIAGE_2026-11.md, RC4a). The ceiling bounds the time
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
        /// (docs/internal/research/ROUNDING_THIN_VOLUME_2026-11.md)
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
        // per edit (docs/internal/research/ROUNDING_COST_2026-11.md section 6). They are those of the mesh as long as version is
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
        // for tests: the pairs of the full pair searches of the last Apply that the separating axes took from the pair test
        internal long AxisApartPairs;
        // for tests: Apply on this thread tests every box pair of a full pair search (no separating axes: the reference,
        // the results must be the same)
        [ThreadStatic] internal static bool NoSeparatingAxesOnThisThread;
        bool useAxes = true;
        // a full pair search over more triangles than this takes no separating axes (20 doubles per triangle in one
        // array; the search then tests every box pair, as before). The limit keeps the array at 1 GiB (int.MaxValue / 16
        // doubles), below every runtime's limit for one object (2 GB on .NET Framework, Array.MaxLength on .NET Core) and
        // below int offsets, so that above it the search is the same on all runtimes. For tests: set lower
        internal const int DefaultMaxAxesTriangles = (int.MaxValue / 16) / TriangleSeparatingAxes.Stride;
        internal static volatile int MaxAxesTriangles = DefaultMaxAxesTriangles;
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
        // for tests: the passes go on proposing edits past the effort limit, as before the stop (every one is rejected at
        // the limit, so the mesh is the same; only SmallestRejectedDrift can be smaller)
        internal bool ProposePastTheLimit;
        // for tests: the proposals within the bound that reached improves after the limit, in the last Apply (0 with the stop)
        internal long ProposalsPastTheLimit;
        // the effort limit is reached: improves rejects every edit from here on (evaluations and pairTests only grow), so
        // no edit is proposed any more (the proposals, 20 to 26 million moves on rotated Thingi10K results that reach the
        // limit, were up to three quarters of the rounding time, docs/internal/design/SNAP_ROUNDING_3D.md section 5.5)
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
            LastFullSearchHubs = LastFullSearchStarsAllPairs = 0;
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
            JointSampleRepairs = JointSampleMoves = 0;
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
            FullPairSearches = IncrementalPairSearches = UnchangedPairSearches = 0;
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
            // edges where the solid touches itself with the sheets crossed in the edge: repaired in a result that is clean otherwise, only counted
            // where degenerate triangles are left (a caller can accept those, OnlyResiduesBlock)
            if (PointIdF != null && atPosition != null && pairs.Count == 0 && false_contacts().Count == 0)
                contact_order_stage(bad.Count == 0);
            // thin parts on the wrong side of the surface: also where nothing was found to repair, but not where parts still cross
            if (RemoveMisplacedParts && KeepMisplacedPartsOnThisThread == false && pairs.Count == 0 && crossed_left() == 0 && remove_misplaced_parts() > 0)
                bad = degenerate_triangles();
            // (a measurement never asked for: dropped with its copy; with CheckOnThisThread taken now and compared)
            if (check)
                measure_now();
            measureDue = false;
            drop_snapshot();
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

        // the components (union-find over the triangles' vertices) and their tolerances: degenerate area DegenerateArea
        // box^2 (box: the diagonal of all triangles, the largest component's if they are far apart; for the degenerate
        // test and the steps that aim at it), the area of the other guards DegenerateArea size^2 (tiny components,
        // triangles that may turn over) and bound
        // max(MaxDisplacement size, UlpFactor ulp(largest coordinate of the component), AbsoluteTolerance), with size the
        // largest component's diagonal, the same for all; only the ulp term is per component. Edits stay
        // within one component (see the class comment), so the drift bound, and the proof of the Hausdorff bound, are per
        // component
        void component_scales()
        {
            List<AxisAlignedBox3d> boxes = gs.MeshRepairMetrics.ComponentBoxes(Mesh, out componentOf);
            nestingMesh = null;
            nestingTree = null;
            int n = Math.Max(boxes.Count, 1);
            measure_parts(boxes);
            areaEpsC = new double[n]; sizeAreaC = new double[n]; maxLengthC = new double[n]; coarseC = new bool[n];
            maxLength = 0;
            // the size: the largest component's diagonal (not the box of all: components far apart would inflate it).
            // A diagonal that is not finite (NaN or infinite: coordinates that are not finite, or finite ones whose extent
            // overflows) makes the size NaN, whatever the order of the components: every edit is rejected (the bound is
            // NaN), no component is removed as tiny or thin (an infinite size would remove every closed component as tiny),
            // and the repair is not clean (ScaleNotFinite: by area nothing is degenerate)
            double size = gs.MeshRepairMetrics.LargestDiagonal(boxes);
            largestDiagonal = size;
            ScaleNotFinite = double.IsNaN(size);
            // the degenerate area: relative to the diagonal of all triangles, as MeshRobustRepair.NotCleanReason, while
            // the components lie close together (that box at most FarApart times the largest component's diagonal):
            // the repair then never calls clean what the evaluator calls degenerate. With the largest component's
            // diagonal, components side by side (eg the pieces of an intersection, box / largest 1.6, or the 29 to 785
            // fragments of a Thingi10K intersection or difference, up to 16) made the test
            // weaker by (box / largest)^2 and the slivers between the two areas stayed. Components far apart (a part
            // 1e4 to 1e12 away) keep the largest component's: with the box's, every triangle of the parts is
            // "degenerate", and the edits that try to fix them deform the far part within its ulp bound (a radius 0.1
            // sphere 1e12 away lost 7e-5 of volume) and cost seconds, while the result stays degenerate by the box
            // anyway (MeshRobustRepair's ScaleDisparity). Not finite (an overflowing box): the largest component's
            var all = AxisAlignedBox3d.Empty;
            foreach (AxisAlignedBox3d bx in boxes)
                all.Contain(bx);
            double areaSize = all.DiagonalLength;
            if (boxes.Count == 0 || double.IsNaN(size) || !(areaSize <= FarApart * size))
                areaSize = size;
            for (int c = 0; c < boxes.Count; ++c) {
                AxisAlignedBox3d bounds = boxes[c];
                double diag = size;
                areaEpsC[c] = relativeDegenerateArea * areaSize * areaSize;
                sizeAreaC[c] = relativeDegenerateArea * diag * diag;
                // (ulp of the largest absolute coordinate, a power of two: 2^k scales keep the same result, bit for bit;
                // a bound that is not finite has no ulp term)
                double largest = Math.Max(bounds.Min.MaxAbs, bounds.Max.MaxAbs);
                double ulpTerm = UlpFactor * ulp(largest);
                if (!(ulpTerm >= 0 && ulpTerm < double.PositiveInfinity))
                    ulpTerm = 0;
                double ml = Math.Max(MaxDisplacement * diag, Math.Max(ulpTerm, AbsoluteTolerance));
                // (a bound that is not finite, from coordinates that are not or a diagonal that overflows, rejects every
                // edit in the component)
                if (!(ml < double.PositiveInfinity))
                    ml = double.NaN;
                maxLengthC[c] = ml;
                coarseC[c] = ulpTerm > MaxDisplacement * diag;
                anyCoarse |= coarseC[c];
                if (!(ml <= maxLength))
                    maxLength = (ml >= 0) ? ml : (maxLength > 0 ? maxLength : ml);
            }
        }

        bool is_bad(int tid)
        {
            return is_bad(Mesh.GetTriangle(tid));
        }

        bool is_bad(Index3i t)
        {
            if (area(t) < areaEps_of(t.a))
                return true;
            Triangle3d tri = triangle(t);
            return ExactTriangleIntersection.IsDegenerate(ref tri);
        }

        static Vector3d key(Vector3d p)
        {
            // -0.0 and 0.0 are the same position
            return new Vector3d(p.x + 0.0, p.y + 0.0, p.z + 0.0);
        }

        void position_add(int v, Vector3d p)
        {
            List<int> list;
            if (atPosition.TryGetValue(key(p), out list) == false)
                atPosition[key(p)] = list = new List<int>(1);
            list.Add(v);
            int least = list.Count > 1 ? Math.Min(canonId[list[0]], v) : v;
            foreach (int u in list)
                canonId[u] = least;
        }

        void position_remove(int v, Vector3d p)
        {
            List<int> list;
            if (atPosition.TryGetValue(key(p), out list) && list.Remove(v)) {
                if (list.Count == 0)
                    atPosition.Remove(key(p));
                else if (canonId[list[0]] == v) {
                    int least = list[0];
                    foreach (int u in list)
                        least = Math.Min(least, u);
                    foreach (int u in list)
                        canonId[u] = least;
                }
            }
        }

        // the vertex id that stands for all vertices at v's position (SharedPositionsTouch), else v
        [MethodImpl(JitHints.Optimize)]
        int canonical(int v)
        {
            if (atPosition == null)
                return v;
            if (check) {
                int fast = canonical_of(v, true), slow = canonical_of(v, false);
                if (fast != slow)
                    throw new InvalidOperationException("MeshRoundingRepair: canonical id differs from the dictionary");
                return fast;
            }
            return canonical_of(v, true);
        }

        [MethodImpl(JitHints.Optimize)]
        int canonical_of(int v, bool cached)
        {
            // (v is at its position in the mesh, with the smallest id there in canonId: that one, or the moved vertex
            // if it is proposed there with a smaller id; the dictionary only if the moved vertex is the smallest one
            // at v's position, which it leaves, or v is the moved vertex)
            if (cached && v != movedV && movedV2 < 0) {
                int least = canonId[v];
                if (least != movedV) {
                    if (movedV >= 0 && movedV < least && key(movedPos) == key(Mesh.GetVertex(v)))
                        return movedV;
                    return least;
                }
            }
            // the smallest id at v's position: the vertices there, the moved one at its proposed position
            Vector3d p = key(pos(v));
            int best = v;
            List<int> list;
            if (atPosition.TryGetValue(p, out list))
                foreach (int u in list)
                    if (u != movedV && u != movedV2 && u < best)
                        best = u;
            if (movedV >= 0 && movedV < best && key(movedPos) == p)
                best = movedV;
            if (movedV2 >= 0 && movedV2 < best && key(movedPos2) == p)
                best = movedV2;
            return best;
        }

        Index3i canonical(Index3i t)
        {
            return new Index3i(canonical(t.a), canonical(t.b), canonical(t.c));
        }

        // do the non-degenerate triangles t and u intersect beyond what they share (MeshRepairMetrics). The projection
        // filter TriangleTriangleFilter decides first where a projection settles the pair with exact Orient2d and
        // comparisons only (along a common axis plane, along the dominant axis of the first triangle's normal, or with one
        // triangle in an axis plane: coplanar neighbours, caps and walls of CAD parts touching at a rim, whose Orient3d is
        // exactly 0 and slow in its exact stage), else the exact test decides: the same answer either way, so the repair
        // is unchanged bit for bit. (A vertex id shared by both triangles means the same position, as the filter requires: the canonical
        // ids are equal exactly at equal positions)
        [MethodImpl(JitHints.Optimize)]
        bool intersects(Index3i t, ref Triangle3d T, Index3i u, ref Triangle3d U)
        {
            Index3i ct = canonical(t), cu = canonical(u);
            if (check) {
                int decision = TriangleTriangleFilter.BeyondShared(ct, ref T, cu, ref U);
                bool exact = ExactTriangleIntersection.IntersectsBeyondShared(ct, ref T, cu, ref U);
                if (decision != TriangleTriangleFilter.Undecided) {
                    if (exact != (decision == TriangleTriangleFilter.Intersecting))
                        throw new InvalidOperationException("MeshRoundingRepair: the projection filter differs from the exact test");
                    System.Threading.Interlocked.Increment(ref FilterDecisions);
                }
                System.Threading.Interlocked.Increment(ref PairTestsChecked);
                int thread = Environment.CurrentManagedThreadId;
                if (checkedThreads.ContainsKey(thread) == false)   // (lock free; TryAdd takes a lock on every call, #2488)
                    checkedThreads.TryAdd(thread, true);
                return exact;
            }
            return TriangleTriangleFilter.IntersectsBeyondShared(ct, ref T, cu, ref U);
        }

        bool intersects(int ta, int tb)
        {
            Index3i a = Mesh.GetTriangle(ta), b = Mesh.GetTriangle(tb);
            Triangle3d A = triangle(a), B = triangle(b);
            if (ExactTriangleIntersection.IsDegenerate(ref A) || ExactTriangleIntersection.IsDegenerate(ref B))
                return false;
            return intersects(a, ref A, b, ref B);
        }


        // ---- spatial queries ----

        [MethodImpl(JitHints.Optimize)]
        void rebuild_tree()
        {
            treeTids = new List<int>(Mesh.TriangleCount);
            foreach (int tid in Mesh.TriangleIndices())
                treeTids.Add(tid);
            // (the boxes per triangle in parallel, each into its own slot: min / max, exact; no edit is pending)
            var boxAt = new AxisAlignedBox3d[treeTids.Count];
            gParallel.ForRange((treeTids.Count + TriangleBlock - 1) / TriangleBlock, (b) => {
                int end = Math.Min(treeTids.Count, (b + 1) * TriangleBlock);
                for (int i = b * TriangleBlock; i < end; ++i)
                    boxAt[i] = box(Mesh.GetTriangle(treeTids[i]));
            });
            tree = new TriangleBoxTree(new List<AxisAlignedBox3d>(boxAt));
            dirty.Clear();
            dirtyTree = null;
            pending.Clear();
            pendingSet.Clear();
            version++;
        }

        void mark_dirty(int tid)
        {
            meshEdits++;
            drop_range(tid);
            index_changed(tid);
            if (exactAtStart != null && tid >= 0 && tid < exactAtStart.Length)
                exactAtStart[tid] = new Index3i(-1, -1, -1);
            dirty.Add(tid);
            pairsStale.Add(tid);
            if (dirtyTree != null && pendingSet.Add(tid))
                pending.Add(tid);
            version++;
            if (Mesh.IsTriangle(tid)) {
                Index3i tv = Mesh.GetTriangle(tid);
                changed.Add(tv.a); changed.Add(tv.b); changed.Add(tv.c);
            }
            // (the changed triangles are searched linearly)
            if (dirty.Count > Math.Max(1024, Mesh.TriangleCount / 16))
                rebuild_tree();
        }

        // the current triangles whose box overlaps query (each once)
        [MethodImpl(JitHints.Optimize)]
        void near(AxisAlignedBox3d query, List<int> result)
        {
            near_core(query, result);
        }

        // the number of triangles near(query) finds, without the list: the same tree queries, rebuilds and scans, so the same
        // count and the same state afterwards (improves no longer adds it to enumeratedNeighbours: the old side counts no neighbours, #2478)
        int near_count(AxisAlignedBox3d query)
        {
            return near_core(query, null);
        }

        // the tree of the dirty triangles, built anew (called by near_core with no proposed position: movedV -1)
        void rebuild_dirty_tree()
        {
            dirtyTids = new List<int>();
            var boxes = new List<AxisAlignedBox3d>();
            foreach (int t in dirty) {
                if (Mesh.IsTriangle(t) == false)
                    continue;
                dirtyTids.Add(t);
                boxes.Add(box(Mesh.GetTriangle(t)));
            }
            dirtyTree = new TriangleBoxTree(boxes);
            DirtyTreeBuilds++;
            dirtyTreeLog?.Add(((long)evaluations << 32) | (uint)dirtyTids.Count);
            pending.Clear();
            pendingSet.Clear();
        }

        // (#2478 lever 2) what a query of near does to its structures, without the query: the dirty tree is rebuilt where near
        // would rebuild it. Where a query is no longer made (the old side from the partner lists, a hub query answered by the hub
        // index), this keeps the structures, and so the order of every later query, as they were
        void sync_near()
        {
            if (dirty.Count == 0 || (dirtyTree != null && pending.Count <= 256))
                return;
            int save = movedV, save2 = movedV2;
            movedV = movedV2 = -1;
            rebuild_dirty_tree();
            movedV = save;
            movedV2 = save2;
        }

        [MethodImpl(JitHints.Optimize)]
        int near_core(AxisAlignedBox3d query, List<int> result)
        {
            int count = 0;
            result?.Clear();
            // (the list overload: no list and no closure per query)
            hits.Clear();
            tree.Query(query, hits);
            foreach (int i in hits) {
                int t = treeTids[i];
                if (dirty.Contains(t) == false && Mesh.IsTriangle(t))
                    { result?.Add(t); count++; }
            }
            if (dirty.Count == 0)
                return count;
            int save = movedV, save2 = movedV2;
            movedV = movedV2 = -1;
            if (dirtyTree == null || pending.Count > 256)
                rebuild_dirty_tree();
            // (a triangle in the tree that changed since is in pending, with its current box; one removed since is skipped)
            hits.Clear();
            dirtyTree.Query(query, hits);
            foreach (int i in hits) {
                int t = dirtyTids[i];
                if (pendingSet.Contains(t) == false && Mesh.IsTriangle(t))
                    { result?.Add(t); count++; }
            }
            if (pending.Count > MaxPendingScanned)
                MaxPendingScanned = pending.Count;
            if (pendingFromMesh) {
                foreach (int t in pending)
                    if (Mesh.IsTriangle(t) && closed_overlap(box(Mesh.GetTriangle(t)), query))
                        { result?.Add(t); count++; }
            } else if (pending.Count > 0) {
                if (pendingBoxVersion != version)
                    refresh_pending_boxes();
                PendingBoxQueries++;
                double x0 = query.Min.x, y0 = query.Min.y, z0 = query.Min.z, x1 = query.Max.x, y1 = query.Max.y, z1 = query.Max.z;
                double[] pb = pendingBox;
                for (int i = 0, o = 0; i < pending.Count; ++i, o += 6) {
                    int t = pending[i];
                    // (the closed boxes overlap, as closed_overlap)
                    if (Mesh.IsTriangle(t) && !(pb[o + 3] < x0 || pb[o] > x1 || pb[o + 4] < y0 || pb[o + 1] > y1 || pb[o + 5] < z0 || pb[o + 2] > z1))
                        { result?.Add(t); count++; }
                }
            }
            if (check && result != null)
                check_near(query, result);
            movedV = save;
            movedV2 = save2;
            return count;
        }

        // the boxes of the pending triangles from the current mesh (called in near with no proposed position: movedV -1)
        [MethodImpl(JitHints.Optimize)]
        void refresh_pending_boxes()
        {
            if (pendingBox.Length < 6 * pending.Count)
                pendingBox = new double[6 * Math.Max(pending.Count, 256)];
            for (int i = 0, o = 0; i < pending.Count; ++i, o += 6) {
                int t = pending[i];
                // (an entry that is no triangle is skipped by the query; it becomes one again only through mark_dirty)
                if (Mesh.IsTriangle(t) == false)
                    continue;
                AxisAlignedBox3d b = box(Mesh.GetTriangle(t));
                pendingBox[o] = b.Min.x; pendingBox[o + 1] = b.Min.y; pendingBox[o + 2] = b.Min.z;
                pendingBox[o + 3] = b.Max.x; pendingBox[o + 4] = b.Max.y; pendingBox[o + 5] = b.Max.z;
            }
            pendingBoxVersion = version;
            PendingBoxRefreshes++;
        }

        // (CheckOnThisThread) the result of near is the set of current triangles whose current box overlaps query, each
        // once: compared with a scan of all triangles
        void check_near(AxisAlignedBox3d query, List<int> result)
        {
            // (the boxes of the current geometry, from the mesh itself: not through pos, so that a proposed position
            // that leaked into near would show)
            var expected = new List<int>();
            foreach (int t in Mesh.TriangleIndices()) {
                Index3i tv = Mesh.GetTriangle(t);
                var b = new AxisAlignedBox3d(Mesh.GetVertex(tv.a));
                b.Contain(Mesh.GetVertex(tv.b)); b.Contain(Mesh.GetVertex(tv.c));
                if (closed_overlap(b, query))
                    expected.Add(t);
            }
            var got = new List<int>(result);
            got.Sort();
            bool same = got.Count == expected.Count;
            for (int i = 0; same && i < got.Count; ++i)
                same = got[i] == expected[i];
            if (same == false)
                throw new InvalidOperationException($"MeshRoundingRepair: near found {got.Count} triangles, a scan {expected.Count}");
            NearChecks++;
        }

        // the closed boxes overlap (as TriangleBoxTree.Query tests; AxisAlignedBox3d.Intersects excludes touching boxes)
        static bool closed_overlap(AxisAlignedBox3d a, AxisAlignedBox3d b)
        {
            return !(a.Max.x < b.Min.x || a.Min.x > b.Max.x || a.Max.y < b.Min.y || a.Min.y > b.Max.y || a.Max.z < b.Min.z || a.Min.z > b.Max.z);
        }

        void remove_triangle(int tid, bool removeIsolatedVertices = false)
        {
            meshEdits++;
            drop_range(tid);
            index_changed(tid);
            snapshot_before_edit();
            pairsStale.Add(tid);
            Mesh.RemoveTriangle(tid, removeIsolatedVertices, false);
        }

        // the intersecting pairs of the current mesh (ta < tb, sorted). Incremental: the pairs of the last call whose
        // triangles are unchanged, and the pairs of the changed triangles (the same set as a full search: the
        // intersection test of two unchanged triangles sees the same positions, and their shared vertices are the
        // same, as canonical ids are equal exactly at equal positions)
        [MethodImpl(JitHints.Optimize)]
        List<Index2i> intersecting_pairs()
        {
            if (tree == null || dirty.Count > 0)
                rebuild_tree();
            List<Index2i> pairs;
            if (lastPairs != null && pairsStale.Count == 0) {
                pairs = new List<Index2i>(lastPairs);
                UnchangedPairSearches++;
            } else if (lastPairs != null && pairsStale.Count <= treeTids.Count / 4) {
                pairs = intersecting_pairs_of_changed();
                IncrementalPairSearches++;
            } else {
                pairs = intersecting_pairs_all();
                FullPairSearches++;
            }
            if (check) {
                // (also the full search with the exact pairs skipped, against one that tests every pair)
                List<Index2i> full = intersecting_pairs_all(skipExact: false);
                bool same = full.Count == pairs.Count;
                for (int i = 0; same && i < full.Count; ++i)
                    same = full[i] == pairs[i];
                if (same == false)
                    throw new InvalidOperationException("MeshRoundingRepair: incremental or skipping intersecting pairs differ from a full search");
            }
            pairsStale.Clear();
            lastPairs = new List<Index2i>(pairs);
            set_partners(pairs);
            return pairs;
        }

        const int LocalScanMaxTriangles = 4096;
        const int LocalScanMinRatio = 16;

        // (#2431) Local initial pair search when CleanUntouchedVertexF certifies that every pair of two untouched
        // triangles is intersection-free and the non-exact (moved) triangle set is small relative to the mesh.
        // Builds a tiny TriangleBoxTree over nonExactTids only and performs one parallel block scan over Mesh
        // guarded by the moved triangles' union AABB, avoiding a full-mesh BVH build when no defects remain.
        [MethodImpl(JitHints.Optimize)]
        List<Index2i> intersecting_pairs_local(List<int> nonExactTids)
        {
            UsedLocalNonExactScan = true;
            FullPairSearches++;
            SkippedExactQueries += Mesh.TriangleCount - nonExactTids.Count;
            List<Index2i> pairs;
            if (nonExactTids.Count == 0) {
                pairs = new List<Index2i>();
            } else {
                int m = nonExactTids.Count;
                var movedBoxes = new List<AxisAlignedBox3d>(m);
                var movedIdx = new Index3i[m];
                var movedTris = new Triangle3d[m];
                var movedDegen = new bool[m];
                var movedUnion = AxisAlignedBox3d.Empty;
                for (int i = 0; i < m; ++i) {
                    Index3i ia = Mesh.GetTriangle(nonExactTids[i]);
                    movedIdx[i] = ia;
                    Triangle3d A = triangle(ia);
                    movedTris[i] = A;
                    movedDegen[i] = ExactTriangleIntersection.IsDegenerate(ref A);
                    AxisAlignedBox3d b = box(ia);
                    movedBoxes.Add(b);
                    if (movedDegen[i] == false)
                        movedUnion.Contain(b);
                }
                if (movedUnion.Min.x > movedUnion.Max.x) {
                    pairs = new List<Index2i>();
                } else {
                    var movedTree = new TriangleBoxTree(movedBoxes);
                    int blocks = triangle_blocks(Mesh);
                    var found = new List<Index2i>[blocks];
                    Action<int> scanBlock = (b) => {
                        int end = Math.Min(Mesh.MaxTriangleID, (b + 1) * TriangleBlock);
                        List<Index2i> local = null;
                        for (int tid = b * TriangleBlock; tid < end; ++tid) {
                            if (Mesh.IsTriangle(tid) == false)
                                continue;
                            Index3i ib = Mesh.GetTriangle(tid);
                            AxisAlignedBox3d bb = box(ib);
                            if (bb.Max.x < movedUnion.Min.x || bb.Min.x > movedUnion.Max.x
                                || bb.Max.y < movedUnion.Min.y || bb.Min.y > movedUnion.Max.y
                                || bb.Max.z < movedUnion.Min.z || bb.Min.z > movedUnion.Max.z)
                                continue;
                            Triangle3d B = triangle(ib);
                            if (ExactTriangleIntersection.IsDegenerate(ref B))
                                continue;
                            bool bExact = exact_triangle(tid);
                            movedTree.Query(bb, (i) => {
                                if (movedDegen[i])
                                    return;
                                int ta = nonExactTids[i];
                                if (ta == tid || (bExact == false && ta > tid))
                                    return;
                                bool hit = ta < tid
                                    ? intersects(movedIdx[i], ref movedTris[i], ib, ref B)
                                    : intersects(ib, ref B, movedIdx[i], ref movedTris[i]);
                                if (hit) {
                                    if (local == null) local = new List<Index2i>();
                                    local.Add(new Index2i(Math.Min(ta, tid), Math.Max(ta, tid)));
                                }
                            });
                        }
                        found[b] = local;
                    };
                    if (blocks <= 1) {
                        if (blocks == 1)
                            scanBlock(0);
                    } else {
                        gParallel.ForRange(blocks, scanBlock);
                    }
                    pairs = new List<Index2i>();
                    for (int b = 0; b < blocks; ++b)
                        if (found[b] != null)
                            pairs.AddRange(found[b]);
                    pairs.Sort((x, y) => x.a != y.a ? x.a.CompareTo(y.a) : x.b.CompareTo(y.b));
                }
            }
            if (check) {
                rebuild_tree();
                List<Index2i> full = intersecting_pairs_all(skipExact: false);
                bool same = full.Count == pairs.Count;
                for (int i = 0; same && i < full.Count; ++i)
                    same = full[i] == pairs[i];
                if (same == false)
                    throw new InvalidOperationException("MeshRoundingRepair: local non-exact intersecting pairs differ from a full search");
            }
            pairsStale.Clear();
            lastPairs = new List<Index2i>(pairs);
            set_partners(pairs);
            return pairs;
        }

        // a triangle of the start with its vertices at their exact positions, unchanged since (its id may have been reused
        // by an edit for another triangle: then its vertices differ)
        bool exact_triangle(int tid)
        {
            if (exactAtStart == null || tid >= exactAtStart.Length || exactAtStart[tid].a < 0)
                return false;
            return Mesh.IsTriangle(tid) && Mesh.GetTriangle(tid) == exactAtStart[tid];
        }

        // the intersecting pairs of the whole mesh (ta < tb, sorted); with skipExact, the pairs of two exact triangles of
        // the start are not tested: they do not intersect beyond what they share (docs/internal/design/ROUNDING_EXACT_PAIRS.md),
        // so the result is the same
        [MethodImpl(JitHints.Optimize)]
        List<Index2i> intersecting_pairs_all(bool skipExact = true)
        {
            int[] tris = treeTids.ToArray();
            bool skip = skipExact && exactAtStart != null;
            // (#2230 Step 1) hub-star decomposition: replace O(d^2) within-star box pairs with MeshStarIntersections,
            // composing with OutlierBoxPartition (#2448) on the hubless triangles. skipExact == false stays the plain
            // ground-truth reference for CheckOnThisThread; near() is untouched so effort budgeting is unchanged.
            int hubDegree = HubDegreeOverrideOnThisThread > 0 ? Math.Max(2, HubDegreeOverrideOnThisThread) : DefaultHubDegree;
            if (skipExact && DisableHubJoinOnThisThread == false && tris.Length >= hubDegree) {
                int[] hubVertices = find_hub_vertices(tris, hubDegree);
                if (hubVertices != null)
                    return intersecting_pairs_all_hubs(tris, hubVertices, skip);
            }
            // (#2359 Stage 1) selective outlier partition + BVH node-slab culling for meshes with long rotated strips.
            // Only active for normal runs with axes enabled (skipExact == false stays the ground-truth reference for
            // CheckOnThisThread; NoSeparatingAxesOnThisThread stays the axes-off reference). near() is untouched so
            // effort / MaxPairTests budgeting on budget-capped runs is unchanged.
            if (skipExact && useAxes && OutlierBoxPartition.DisableOnThisThread == false && tris.Length >= 2) {
                var triBoxes = new AxisAlignedBox3d[tris.Length];
                gParallel.ForRange((tris.Length + TriangleBlock - 1) / TriangleBlock, (b) => {
                    int end = Math.Min(tris.Length, (b + 1) * TriangleBlock);
                    for (int i = b * TriangleBlock; i < end; ++i)
                        triBoxes[i] = box(Mesh.GetTriangle(tris[i]));
                });
                OutlierBoxPartition.GetTriangleDelegate getTri = (int idx, out Vector3d v0, out Vector3d v1, out Vector3d v2) => {
                    Triangle3d t = triangle(Mesh.GetTriangle(tris[idx]));
                    v0 = t.V0; v1 = t.V1; v2 = t.V2;
                };
                OutlierBoxPartition part = OutlierBoxPartition.TryBuild(tris.Length, triBoxes, getTri);
                if (part != null)
                    return intersecting_pairs_all_partitioned(tris, triBoxes, part, getTri, skip);
            }
            // The separating axes of every triangle of the tree, once (TriangleSeparatingAxes: a pair that is apart
            // along one of them has no common point, so its pair test would say "not intersecting"): on results with
            // long thin triangles on tilted faces a query has hundreds of box neighbours and none of them intersects
            // (docs/internal/research/ROUNDING_COST_2026-11.md section 5). Not for the full search of the check, which tests
            // every pair. The mesh does not change during the search (no edit is pending: the tree is the mesh)
            double[] axes = null;
            if (skipExact && useAxes && tris.Length <= MaxAxesTriangles) {
                axes = new double[TriangleSeparatingAxes.Stride * tris.Length];
                gParallel.ForRange((tris.Length + TriangleBlock - 1) / TriangleBlock, (b) => {
                    int end = Math.Min(tris.Length, (b + 1) * TriangleBlock);
                    for (int i = b * TriangleBlock; i < end; ++i) {
                        // (the corners the pair test sees)
                        Triangle3d T = triangle(Mesh.GetTriangle(tris[i]));
                        TriangleSeparatingAxes.Compute(T.V0, T.V1, T.V2, axes, TriangleSeparatingAxes.Stride * i);
                    }
                });
            }
            // (per triangle, in triangle order: deterministic without a lock; the skipped triangles and the pairs the axes
            // took are marked or counted per slot and summed afterwards, so the threads share no counter)
            var found = new List<Index2i>[tris.Length];
            bool[] skippedAt = skip ? new bool[tris.Length] : null;
            int[] apartAt = axes != null ? new int[tris.Length] : null;
            gParallel.ForRangeSmall(tris.Length, (k) => {
                int ta = tris[k];
                // (an exact triangle's pairs with the others are found from those)
                if (skip && exact_triangle(ta)) {
                    skippedAt[k] = true;
                    return;
                }
                Index3i ia = Mesh.GetTriangle(ta);
                Triangle3d A = triangle(ia);
                if (ExactTriangleIntersection.IsDegenerate(ref A))
                    return;
                List<Index2i> local = null;
                int apartHere = 0;
                tree.Query(box(ia), (i) => {
                    int tb = tris[i];
                    // (a pair of two triangles that are not skipped once, from the smaller id; one with a skipped
                    // triangle from the other)
                    if (tb == ta || (tb < ta && (skip == false || exact_triangle(tb) == false))) return;
                    Index3i ib = Mesh.GetTriangle(tb);
                    Triangle3d B = triangle(ib);
                    if (axes != null && (TriangleSeparatingAxes.Apart(axes, TriangleSeparatingAxes.Stride * k, B.V0, B.V1, B.V2)
                        || TriangleSeparatingAxes.Apart(axes, TriangleSeparatingAxes.Stride * i, A.V0, A.V1, A.V2))) {
                        apartHere++;
                        // (CheckOnThisThread: the pair test must agree; the counts of the check stay those without the axes)
                        if (check && ExactTriangleIntersection.IsDegenerate(ref B) == false && (ta < tb ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A)))
                            throw new InvalidOperationException("MeshRoundingRepair: two triangles apart along a separating axis intersect");
                        return;
                    }
                    if (ExactTriangleIntersection.IsDegenerate(ref B)) return;
                    // (the smaller id first, as without the skip)
                    bool hit = ta < tb ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A);
                    if (hit) {
                        if (local == null) local = new List<Index2i>();
                        local.Add(new Index2i(Math.Min(ta, tb), Math.Max(ta, tb)));
                    }
                });
                found[k] = local;
                if (apartAt != null)
                    apartAt[k] = apartHere;
            });
            if (apartAt != null) {
                long apart = 0;
                foreach (int n in apartAt)
                    apart += n;
                AxisApartPairs += apart;
            }
            if (skip) {
                long skipped = 0;
                foreach (bool b in skippedAt)
                    if (b) ++skipped;
                SkippedExactQueries += skipped;
            }
            var pairs = new List<Index2i>();
            foreach (List<Index2i> local in found)
                if (local != null)
                    pairs.AddRange(local);
            pairs.Sort((x, y) => x.a != y.a ? x.a.CompareTo(y.a) : x.b.CompareTo(y.b));
            return pairs;
        }

        // the boxes of the triangles in a frame aligned to them (ExactMeshAlignedBoxes), or null where the given ones do
        AxisAlignedBox3d[] aligned_boxes(int[] tris, AxisAlignedBox3d[] triBoxes)
        {
            List<AxisAlignedBox3d> aligned = ExactMeshAlignedBoxes.TryBuild(triBoxes, (int idx, out Vector3d v0, out Vector3d v1, out Vector3d v2) => {
                Triangle3d t = triangle(Mesh.GetTriangle(tris[idx]));
                v0 = t.V0; v1 = t.V1; v2 = t.V2;
            });
            return aligned == null ? null : aligned.ToArray();
        }

        // (#2359 Stage 1) partitioned full pair search for meshes with long rotated strips: disjoint (N,N), (O,N), (O,O)
        // when skip == false, or non-exact queries against NormTree (with QueryAgainstAxes for outliers) + OutTree when
        // skip == true. Produces the exact same sorted pair list as the unpartitioned search; near() is untouched.
        [MethodImpl(JitHints.Optimize)]
        List<Index2i> intersecting_pairs_all_partitioned(int[] tris, AxisAlignedBox3d[] triBoxes,
            OutlierBoxPartition part, OutlierBoxPartition.GetTriangleDelegate getTri, bool skip)
        {
            int[] normIdx = part.NormalIndices;
            int[] outIdx = part.OutlierIndices;
            AxisAlignedBox3d[] outBoxes = part.OutlierBoxes;
            double[] outAxes = part.OutlierAxes;
            var pairs = new List<Index2i>();

            if (skip == false) {
                long apartTotal = 0;
                // 1) Normal-Normal self-join
                if (part.NormTree != null) {
                    List<Index2i> normTasks = part.NormTree.SelfPairTasks(256);
                    var normFound = new List<Index2i>[normTasks.Count];
                    gParallel.ForRange(normTasks.Count, (k) => {
                        List<Index2i> local = null;
                        part.NormTree.SelfPairs(normTasks[k], (ni, nj) => {
                            int ta = tris[normIdx[ni]], tb = tris[normIdx[nj]];
                            if (ta > tb) { int tmp = ta; ta = tb; tb = tmp; }
                            Index3i ia = Mesh.GetTriangle(ta), ib = Mesh.GetTriangle(tb);
                            Triangle3d A = triangle(ia), B = triangle(ib);
                            if (ExactTriangleIntersection.IsDegenerate(ref A) || ExactTriangleIntersection.IsDegenerate(ref B))
                                return true;
                            if (intersects(ia, ref A, ib, ref B)) {
                                if (local == null) local = new List<Index2i>();
                                local.Add(new Index2i(ta, tb));
                            }
                            return true;
                        });
                        normFound[k] = local;
                    });
                    foreach (List<Index2i> local in normFound)
                        if (local != null) pairs.AddRange(local);

                    // 2) Outlier -> Normal BVH node-slab culled queries + vertex-level Apart
                    int outCount = outIdx.Length;
                    var outNormFound = new List<Index2i>[outCount];
                    var outApart = new int[outCount];
                    gParallel.ForRange(outCount, () => new List<int>(), (oi, hits) => {
                        int ta = tris[outIdx[oi]];
                        Index3i ia = Mesh.GetTriangle(ta);
                        Triangle3d A = triangle(ia);
                        if (ExactTriangleIntersection.IsDegenerate(ref A))
                            return;
                        hits.Clear();
                        if (check)
                            part.NormTree.Query(outBoxes[oi], hits);
                        else
                            part.NormTree.QueryAgainstAxes(outBoxes[oi], outAxes, TriangleSeparatingAxes.Stride * oi, hits);
                        List<Index2i> local = null;
                        int apartHere = 0;
                        for (int h = 0; h < hits.Count; ++h) {
                            int nidx = normIdx[hits[h]];
                            int tb = tris[nidx];
                            Index3i ib = Mesh.GetTriangle(tb);
                            Triangle3d B = triangle(ib);
                            if (check) {
                                AxisAlignedBox3d bb = triBoxes[nidx];
                                if (TriangleSeparatingAxes.BoxApart(outAxes, TriangleSeparatingAxes.Stride * oi, bb.Min.x, bb.Min.y, bb.Min.z, bb.Max.x, bb.Max.y, bb.Max.z)) {
                                    if (ExactTriangleIntersection.IsDegenerate(ref B) == false && (ta < tb ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A)))
                                        throw new InvalidOperationException("MeshRoundingRepair: box apart along a separating axis intersects");
                                    continue;
                                }
                            }
                            if (TriangleSeparatingAxes.Apart(outAxes, TriangleSeparatingAxes.Stride * oi, B.V0, B.V1, B.V2)) {
                                apartHere++;
                                if (check && ExactTriangleIntersection.IsDegenerate(ref B) == false && (ta < tb ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A)))
                                    throw new InvalidOperationException("MeshRoundingRepair: two triangles apart along a separating axis intersect");
                                continue;
                            }
                            if (ExactTriangleIntersection.IsDegenerate(ref B)) continue;
                            bool hit = ta < tb ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A);
                            if (hit) {
                                if (local == null) local = new List<Index2i>();
                                local.Add(new Index2i(Math.Min(ta, tb), Math.Max(ta, tb)));
                            }
                        }
                        outNormFound[oi] = local;
                        outApart[oi] = apartHere;
                    });
                    foreach (List<Index2i> local in outNormFound)
                        if (local != null) pairs.AddRange(local);
                    foreach (int c in outApart) apartTotal += c;
                }

                // 3) Outlier-Outlier (already axis-filtered and canonically deduplicated; in check mode verify dropped pairs too)
                long[] ooCands = part.CollectOutlierOutlierCandidates(getTri, out _, filterAxes: !check);
                if (ooCands.Length > 0) {
                    const int Block = 1024;
                    int blocks = (ooCands.Length + Block - 1) / Block;
                    var ooFound = new List<Index2i>[blocks];
                    gParallel.ForRange(blocks, (b) => {
                        int end = Math.Min(ooCands.Length, (b + 1) * Block);
                        List<Index2i> local = null;
                        for (int q = b * Block; q < end; ++q) {
                            long pr = ooCands[q];
                            int oi = (int)(pr >> 32), oj = (int)(uint)pr;
                            int ta = tris[outIdx[oi]], tb = tris[outIdx[oj]];
                            if (ta > tb) { int tmp = ta; ta = tb; tb = tmp; int t2 = oi; oi = oj; oj = t2; }
                            Index3i ia = Mesh.GetTriangle(ta), ib = Mesh.GetTriangle(tb);
                            Triangle3d A = triangle(ia), B = triangle(ib);
                            if (check && (TriangleSeparatingAxes.Apart(outAxes, TriangleSeparatingAxes.Stride * oi, B.V0, B.V1, B.V2)
                                || TriangleSeparatingAxes.Apart(outAxes, TriangleSeparatingAxes.Stride * oj, A.V0, A.V1, A.V2))) {
                                if (ExactTriangleIntersection.IsDegenerate(ref A) == false && ExactTriangleIntersection.IsDegenerate(ref B) == false && intersects(ia, ref A, ib, ref B))
                                    throw new InvalidOperationException("MeshRoundingRepair: two triangles apart along a separating axis intersect");
                                continue;
                            }
                            if (ExactTriangleIntersection.IsDegenerate(ref A) || ExactTriangleIntersection.IsDegenerate(ref B))
                                continue;
                            if (intersects(ia, ref A, ib, ref B)) {
                                if (local == null) local = new List<Index2i>();
                                local.Add(new Index2i(ta, tb));
                            }
                        }
                        ooFound[b] = local;
                    });
                    foreach (List<Index2i> local in ooFound)
                        if (local != null) pairs.AddRange(local);
                }

                AxisApartPairs += apartTotal;
                pairs.Sort((x, y) => x.a != y.a ? x.a.CompareTo(y.a) : x.b.CompareTo(y.b));
                return pairs;
            }

            // skip == true: only non-exact triangles initiate queries (pairs of two exact triangles are skipped,
            // matching intersecting_pairs_all)
            int[] outSlotOf = part.OutlierSlotOf;
            var found = new List<Index2i>[tris.Length];
            var skippedAt = new bool[tris.Length];
            var apartAt = new int[tris.Length];
            bool needStamp = part.OutBoxOwner != null;
            int outLen = outIdx.Length;
            gParallel.ForRange(tris.Length, () => new SkipQueryScratch(needStamp ? outLen : 0), (k, sc) => {
                int ta = tris[k];
                if (exact_triangle(ta)) {
                    skippedAt[k] = true;
                    return;
                }
                Index3i ia = Mesh.GetTriangle(ta);
                Triangle3d A = triangle(ia);
                if (ExactTriangleIntersection.IsDegenerate(ref A))
                    return;
                List<Index2i> local = null;
                int apartHere = 0;
                int oi = outSlotOf[k];

                if (part.NormTree != null) {
                    sc.NormHits.Clear();
                    if (oi >= 0 && !check)
                        part.NormTree.QueryAgainstAxes(outBoxes[oi], outAxes, TriangleSeparatingAxes.Stride * oi, sc.NormHits);
                    else
                        part.NormTree.Query(triBoxes[k], sc.NormHits);
                    for (int h = 0; h < sc.NormHits.Count; ++h) {
                        int nidx = normIdx[sc.NormHits[h]];
                        int tb = tris[nidx];
                        if (tb == ta || (tb < ta && exact_triangle(tb) == false)) continue;
                        Index3i ib = Mesh.GetTriangle(tb);
                        Triangle3d B = triangle(ib);
                        if (check && oi >= 0) {
                            AxisAlignedBox3d bb = triBoxes[nidx];
                            if (TriangleSeparatingAxes.BoxApart(outAxes, TriangleSeparatingAxes.Stride * oi, bb.Min.x, bb.Min.y, bb.Min.z, bb.Max.x, bb.Max.y, bb.Max.z)) {
                                if (ExactTriangleIntersection.IsDegenerate(ref B) == false && (ta < tb ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A)))
                                    throw new InvalidOperationException("MeshRoundingRepair: box apart along a separating axis intersects");
                                continue;
                            }
                        }
                        if (oi >= 0 && TriangleSeparatingAxes.Apart(outAxes, TriangleSeparatingAxes.Stride * oi, B.V0, B.V1, B.V2)) {
                            apartHere++;
                            if (check && ExactTriangleIntersection.IsDegenerate(ref B) == false && (ta < tb ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A)))
                                throw new InvalidOperationException("MeshRoundingRepair: two triangles apart along a separating axis intersect");
                            continue;
                        }
                        if (ExactTriangleIntersection.IsDegenerate(ref B)) continue;
                        bool hit = ta < tb ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A);
                        if (hit) {
                            if (local == null) local = new List<Index2i>();
                            local.Add(new Index2i(Math.Min(ta, tb), Math.Max(ta, tb)));
                        }
                    }
                }
                if (part.OutTree != null) {
                    sc.OutHits.Clear();
                    part.QueryOutliers(triBoxes[k], sc.RawOut, sc.SeenStamp, ref sc.Stamp, sc.OutHits, filterBoxApart: !check);
                    for (int h = 0; h < sc.OutHits.Count; ++h) {
                        int oj = sc.OutHits[h];
                        int tb = tris[outIdx[oj]];
                        if (tb == ta || (tb < ta && exact_triangle(tb) == false)) continue;
                        Index3i ib = Mesh.GetTriangle(tb);
                        Triangle3d B = triangle(ib);
                        if (check) {
                            AxisAlignedBox3d ba = triBoxes[k];
                            if (TriangleSeparatingAxes.BoxApart(outAxes, TriangleSeparatingAxes.Stride * oj, ba.Min.x, ba.Min.y, ba.Min.z, ba.Max.x, ba.Max.y, ba.Max.z)) {
                                if (ExactTriangleIntersection.IsDegenerate(ref B) == false && (ta < tb ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A)))
                                    throw new InvalidOperationException("MeshRoundingRepair: box apart along a separating axis intersects");
                                continue;
                            }
                        }
                        if (TriangleSeparatingAxes.Apart(outAxes, TriangleSeparatingAxes.Stride * oj, A.V0, A.V1, A.V2)
                            || (oi >= 0 && TriangleSeparatingAxes.Apart(outAxes, TriangleSeparatingAxes.Stride * oi, B.V0, B.V1, B.V2))) {
                            apartHere++;
                            if (check && ExactTriangleIntersection.IsDegenerate(ref B) == false && (ta < tb ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A)))
                                throw new InvalidOperationException("MeshRoundingRepair: two triangles apart along a separating axis intersect");
                            continue;
                        }
                        if (ExactTriangleIntersection.IsDegenerate(ref B)) continue;
                        bool hit = ta < tb ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A);
                        if (hit) {
                            if (local == null) local = new List<Index2i>();
                            local.Add(new Index2i(Math.Min(ta, tb), Math.Max(ta, tb)));
                        }
                    }
                }
                found[k] = local;
                apartAt[k] = apartHere;
            });
            long apart = 0;
            foreach (int n in apartAt) apart += n;
            AxisApartPairs += apart;
            long skipped = 0;
            foreach (bool b in skippedAt) if (b) ++skipped;
            SkippedExactQueries += skipped;
            foreach (List<Index2i> local in found)
                if (local != null) pairs.AddRange(local);
            pairs.Sort((x, y) => x.a != y.a ? x.a.CompareTo(y.a) : x.b.CompareTo(y.b));
            return pairs;
        }

        sealed class SkipQueryScratch
        {
            public readonly List<int> NormHits = new List<int>();
            public readonly List<int> RawOut = new List<int>();
            public readonly List<int> OutHits = new List<int>();
            public readonly int[] SeenStamp;
            public int Stamp;
            public SkipQueryScratch(int stampLen) { if (stampLen > 0) SeenStamp = new int[stampLen]; }
        }

        // (#2230 Step 1) find raw mesh vertex ids with degree >= hubDegree among non-degenerate triangles in tris
        int[] find_hub_vertices(int[] tris, int hubDegree)
        {
            int maxV = Mesh.MaxVertexID;
            if (maxV <= 0)
                return null;
            var degree = new int[maxV];
            for (int k = 0; k < tris.Length; ++k) {
                Index3i tv = Mesh.GetTriangle(tris[k]);
                Triangle3d T = triangle(tv);
                if (ExactTriangleIntersection.IsDegenerate(ref T))
                    continue;
                degree[tv.a]++;
                degree[tv.b]++;
                degree[tv.c]++;
            }
            List<int> hubs = null;
            for (int v = 0; v < maxV; ++v)
                if (degree[v] >= hubDegree)
                    (hubs ?? (hubs = new List<int>())).Add(v);
            return hubs == null ? null : hubs.ToArray();
        }

        struct RoundingHubItem
        {
            // 0: withoutHub self (!skip), 1: hub group vs withoutHub, 2: hub group g vs hub group g2,
            // 3: star candidates, 4: star fallback all-pairs, 5: withoutHub O->N (!skip), 6: withoutHub O-O (!skip),
            // 7: non-exact withoutHub -> withoutHub (skip), 8: non-exact withoutHub -> exact in hub group g (skip),
            // 9: non-exact in hub group g2 -> exact in hub group g (skip)
            public int Kind;
            public int A, B, From, To;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int shared_hub_raw(Index3i x, Index3i y, int[] hubIndex)
        {
            int best = int.MaxValue;
            int h = hubIndex[x.a];
            if (h >= 0 && h < best && (x.a == y.a || x.a == y.b || x.a == y.c)) best = h;
            h = hubIndex[x.b];
            if (h >= 0 && h < best && (x.b == y.a || x.b == y.b || x.b == y.c)) best = h;
            h = hubIndex[x.c];
            if (h >= 0 && h < best && (x.c == y.a || x.c == y.b || x.c == y.c)) best = h;
            return best == int.MaxValue ? -1 : best;
        }

        [MethodImpl(JitHints.Optimize)]
        void test_hub_pair(int[] tris, int ki, int kj, double[] triAxes, ref List<Index2i> local, ref int apartHere)
        {
            int ta = tris[ki], tb = tris[kj];
            if (ta > tb) { int tmp = ta; ta = tb; tb = tmp; int tk = ki; ki = kj; kj = tk; }
            Index3i ia = Mesh.GetTriangle(ta), ib = Mesh.GetTriangle(tb);
            Triangle3d A = triangle(ia), B = triangle(ib);
            if (triAxes != null && (TriangleSeparatingAxes.Apart(triAxes, TriangleSeparatingAxes.Stride * ki, B.V0, B.V1, B.V2)
                || TriangleSeparatingAxes.Apart(triAxes, TriangleSeparatingAxes.Stride * kj, A.V0, A.V1, A.V2))) {
                apartHere++;
                if (check && intersects(ia, ref A, ib, ref B))
                    throw new InvalidOperationException("MeshRoundingRepair: two triangles apart along a separating axis intersect");
                return;
            }
            if (intersects(ia, ref A, ib, ref B)) {
                if (local == null) local = new List<Index2i>();
                local.Add(new Index2i(ta, tb));
            }
        }

        // (#2230 Step 1) hub-star full pair search, composing with OutlierBoxPartition (#2448) on withoutHub.
        // Produces the exact same sorted pair list (and SkippedExactQueries) as the unaccelerated intersecting_pairs_all.
        [MethodImpl(JitHints.Optimize)]
        List<Index2i> intersecting_pairs_all_hubs(int[] tris, int[] hubVertices, bool skip)
        {
            const int HubChunkTriangles = 2048, HubChunkKeys = 4096, HubChunkPairs = 1 << 18, SkipNoHubChunk = 256;
            int n = tris.Length, nh = hubVertices.Length;

            // Count SkippedExactQueries over all tris[k] (including degenerate exact triangles, matching intersecting_pairs_all)
            bool[] isExact = null;
            if (skip) {
                isExact = new bool[n];
                long skipped = 0;
                for (int k = 0; k < n; ++k) {
                    if (exact_triangle(tris[k])) {
                        isExact[k] = true;
                        skipped++;
                    }
                }
                SkippedExactQueries += skipped;
            }

            var triBoxes = new AxisAlignedBox3d[n];
            var isDeg = new bool[n];
            double[] triAxes = (useAxes && n <= MaxAxesTriangles) ? new double[TriangleSeparatingAxes.Stride * n] : null;
            gParallel.ForRange((n + TriangleBlock - 1) / TriangleBlock, (b) => {
                int end = Math.Min(n, (b + 1) * TriangleBlock);
                for (int k = b * TriangleBlock; k < end; ++k) {
                    Index3i tv = Mesh.GetTriangle(tris[k]);
                    Triangle3d T = triangle(tv);
                    isDeg[k] = ExactTriangleIntersection.IsDegenerate(ref T);
                    AxisAlignedBox3d bx = new AxisAlignedBox3d(T.V0);
                    bx.Contain(T.V1);
                    bx.Contain(T.V2);
                    triBoxes[k] = bx;
                    if (triAxes != null && isDeg[k] == false)
                        TriangleSeparatingAxes.Compute(T.V0, T.V1, T.V2, triAxes, TriangleSeparatingAxes.Stride * k);
                }
            });

            var hubIndex = new int[Mesh.MaxVertexID];
            for (int v = 0; v < hubIndex.Length; ++v)
                hubIndex[v] = -1;
            for (int h = 0; h < nh; ++h)
                hubIndex[hubVertices[h]] = h;

            var members = new List<int>[nh];
            var groupNonExact = skip ? new List<int>[nh] : null;
            var groupHasExact = skip ? new bool[nh] : null;
            var starLists = new List<int>[nh];
            var starHasNonExact = skip ? new bool[nh] : null;
            var withoutHub = new List<int>();
            var noHubNonExact = skip ? new List<int>() : null;

            for (int k = 0; k < n; ++k) {
                if (isDeg[k])
                    continue;
                Index3i tv = Mesh.GetTriangle(tris[k]);
                int h0 = hubIndex[tv.a], h1 = hubIndex[tv.b], h2 = hubIndex[tv.c];
                int g = int.MaxValue;
                bool nonEx = skip == false || isExact[k] == false;
                if (h0 >= 0) {
                    if (h0 < g) g = h0;
                    (starLists[h0] ?? (starLists[h0] = new List<int>())).Add(k);
                    if (skip && nonEx) starHasNonExact[h0] = true;
                }
                if (h1 >= 0 && h1 != h0) {
                    if (h1 < g) g = h1;
                    (starLists[h1] ?? (starLists[h1] = new List<int>())).Add(k);
                    if (skip && nonEx) starHasNonExact[h1] = true;
                }
                if (h2 >= 0 && h2 != h0 && h2 != h1) {
                    if (h2 < g) g = h2;
                    (starLists[h2] ?? (starLists[h2] = new List<int>())).Add(k);
                    if (skip && nonEx) starHasNonExact[h2] = true;
                }
                if (g == int.MaxValue) {
                    int wi = withoutHub.Count;
                    withoutHub.Add(k);
                    if (skip && nonEx) noHubNonExact.Add(wi);
                } else {
                    (members[g] ?? (members[g] = new List<int>())).Add(k);
                    if (skip) {
                        if (nonEx) (groupNonExact[g] ?? (groupNonExact[g] = new List<int>())).Add(k);
                        else groupHasExact[g] = true;
                    }
                }
            }

            bool useTighterBv = useAxes && OutlierBoxPartition.DisableOnThisThread == false;
            TriangleBoxTree treeN = null;
            OutlierBoxPartition partN = null;
            long[] ooCandsN = null;
            if (withoutHub.Count > 0) {
                var nb = new List<AxisAlignedBox3d>(withoutHub.Count);
                for (int wi = 0; wi < withoutHub.Count; ++wi)
                    nb.Add(triBoxes[withoutHub[wi]]);
                if (useTighterBv) {
                    OutlierBoxPartition.GetTriangleDelegate getNoHubTri = (int idx, out Vector3d v0, out Vector3d v1, out Vector3d v2) => {
                        Triangle3d t = triangle(Mesh.GetTriangle(tris[withoutHub[idx]]));
                        v0 = t.V0; v1 = t.V1; v2 = t.V2;
                    };
                    partN = OutlierBoxPartition.TryBuild(withoutHub.Count, nb, getNoHubTri);
                    if (partN != null && skip == false)
                        ooCandsN = partN.CollectOutlierOutlierCandidates(getNoHubTri, out _, filterAxes: !check);
                }
            }
            // (#2230 step 2) as in ExactMeshArrangement.self_pairs_hubs: without the partition, every box in a frame aligned to the
            // triangles, the same pairs
            if (partN == null) {
                if (useTighterBv)
                    triBoxes = aligned_boxes(tris, triBoxes) ?? triBoxes;
                if (withoutHub.Count > 0) {
                    var nb = new List<AxisAlignedBox3d>(withoutHub.Count);
                    for (int wi = 0; wi < withoutHub.Count; ++wi)
                        nb.Add(triBoxes[withoutHub[wi]]);
                    treeN = new TriangleBoxTree(nb);
                }
            }

            var treeG = new TriangleBoxTree[nh];
            var boxG = new AxisAlignedBox3d[nh];
            for (int g = 0; g < nh; ++g) {
                if (members[g] == null) continue;
                var gb = new List<AxisAlignedBox3d>(members[g].Count);
                AxisAlignedBox3d u = AxisAlignedBox3d.Empty;
                foreach (int k in members[g]) {
                    AxisAlignedBox3d b = triBoxes[k];
                    gb.Add(b);
                    u.Contain(b);
                }
                treeG[g] = new TriangleBoxTree(gb);
                boxG[g] = u;
            }

            var starTris = new int[nh][];
            var starKeys = new long[nh][];
            var starAll = new bool[nh];
            gParallel.ForRange(nh, (h) => {
                List<int> list = starLists[h];
                if (list == null || list.Count < 2 || (skip && starHasNonExact[h] == false)) {
                    starTris[h] = new int[0];
                    starKeys[h] = new long[0];
                    return;
                }
                int hv = hubVertices[h];
                int d = list.Count;
                var a = new Vector3d[d];
                var b = new Vector3d[d];
                for (int j = 0; j < d; ++j) {
                    Index3i tv = Mesh.GetTriangle(tris[list[j]]);
                    int first = -1;
                    for (int c = 0; c < 3; ++c) {
                        int v = tv[c];
                        if (v == hv) continue;
                        if (first < 0) { a[j] = Mesh.GetVertex(v); first = c; }
                        else b[j] = Mesh.GetVertex(v);
                    }
                }
                starTris[h] = list.ToArray();
                starKeys[h] = gs.MeshStarIntersections.Candidates(Mesh.GetVertex(hv), a, b, d);
                starAll[h] = starKeys[h] == null;
            });

            int allPairsStars = 0;
            for (int h = 0; h < nh; ++h)
                if (starAll[h]) allPairsStars++;
            LastFullSearchHubs = nh;
            LastFullSearchStarsAllPairs = allPairsStars;

            var items = new List<RoundingHubItem>();
            List<Index2i> tasksN = null;
            if (skip == false) {
                TriangleBoxTree selfTree = partN != null ? partN.NormTree : treeN;
                tasksN = selfTree != null ? selfTree.SelfPairTasks(256) : null;
                if (tasksN != null)
                    for (int k = 0; k < tasksN.Count; ++k)
                        items.Add(new RoundingHubItem { Kind = 0, A = k });
                if (partN != null) {
                    if (partN.NormTree != null) {
                        const int OutBlock = 16;
                        for (int from = 0; from < partN.OutlierIndices.Length; from += OutBlock)
                            items.Add(new RoundingHubItem { Kind = 5, From = from, To = Math.Min(partN.OutlierIndices.Length, from + OutBlock) });
                    }
                    if (ooCandsN != null && ooCandsN.Length > 0) {
                        const int OoBlock = 1024;
                        for (int from = 0; from < ooCandsN.Length; from += OoBlock)
                            items.Add(new RoundingHubItem { Kind = 6, From = from, To = Math.Min(ooCandsN.Length, from + OoBlock) });
                    }
                }
                for (int g = 0; g < nh; ++g) {
                    if (members[g] == null) continue;
                    if (treeN != null || partN != null)
                        for (int from = 0; from < members[g].Count; from += HubChunkTriangles)
                            items.Add(new RoundingHubItem { Kind = 1, A = g, From = from, To = Math.Min(members[g].Count, from + HubChunkTriangles) });
                }
            } else {
                if (noHubNonExact.Count > 0)
                    for (int from = 0; from < noHubNonExact.Count; from += SkipNoHubChunk)
                        items.Add(new RoundingHubItem { Kind = 7, From = from, To = Math.Min(noHubNonExact.Count, from + SkipNoHubChunk) });
                for (int g = 0; g < nh; ++g) {
                    if (members[g] == null) continue;
                    if ((treeN != null || partN != null) && groupNonExact[g] != null)
                        for (int from = 0; from < groupNonExact[g].Count; from += HubChunkTriangles)
                            items.Add(new RoundingHubItem { Kind = 1, A = g, From = from, To = Math.Min(groupNonExact[g].Count, from + HubChunkTriangles) });
                    if (groupHasExact[g] && noHubNonExact.Count > 0)
                        for (int from = 0; from < noHubNonExact.Count; from += HubChunkTriangles)
                            items.Add(new RoundingHubItem { Kind = 8, A = g, From = from, To = Math.Min(noHubNonExact.Count, from + HubChunkTriangles) });
                }
            }

            // hub-group pairs whose AABBs touch, sorted ascending (g, g2)
            var gids = new List<int>();
            var gboxes = new List<AxisAlignedBox3d>();
            for (int g = 0; g < nh; ++g)
                if (members[g] != null) { gids.Add(g); gboxes.Add(boxG[g]); }
            var touching = new List<Index2i>();
            if (gids.Count > 1) {
                var gTree = new TriangleBoxTree(gboxes);
                var gPairs = new List<Index2i>();
                foreach (Index2i task in gTree.SelfPairTasks(1))
                    gTree.SelfPairs(task, gPairs);
                foreach (Index2i pr in gPairs) {
                    int x = gids[pr.a], y = gids[pr.b];
                    touching.Add(x < y ? new Index2i(x, y) : new Index2i(y, x));
                }
                touching.Sort((u, v) => u.a != v.a ? u.a.CompareTo(v.a) : u.b.CompareTo(v.b));
            }
            foreach (Index2i pr in touching) {
                int g = pr.a, g2 = pr.b;
                if (skip == false) {
                    int q = members[g].Count <= members[g2].Count ? g : g2, t = q == g ? g2 : g;
                    for (int from = 0; from < members[q].Count; from += HubChunkTriangles)
                        items.Add(new RoundingHubItem { Kind = 2, A = q, B = t, From = from, To = Math.Min(members[q].Count, from + HubChunkTriangles) });
                } else {
                    if (groupNonExact[g] != null)
                        for (int from = 0; from < groupNonExact[g].Count; from += HubChunkTriangles)
                            items.Add(new RoundingHubItem { Kind = 2, A = g, B = g2, From = from, To = Math.Min(groupNonExact[g].Count, from + HubChunkTriangles) });
                    if (groupHasExact[g] && groupNonExact[g2] != null)
                        for (int from = 0; from < groupNonExact[g2].Count; from += HubChunkTriangles)
                            items.Add(new RoundingHubItem { Kind = 9, A = g2, B = g, From = from, To = Math.Min(groupNonExact[g2].Count, from + HubChunkTriangles) });
                }
            }
            for (int h = 0; h < nh; ++h) {
                int d = starTris[h].Length;
                if (d < 2) continue;
                if (starAll[h]) {
                    long rowPairs = Math.Max(1, HubChunkPairs / d);
                    for (long from = 0; from < d - 1; from += rowPairs)
                        items.Add(new RoundingHubItem { Kind = 4, A = h, From = (int)from, To = (int)Math.Min(d - 1, from + rowPairs) });
                } else {
                    int nk = starKeys[h].Length;
                    for (int from = 0; from < nk; from += HubChunkKeys)
                        items.Add(new RoundingHubItem { Kind = 3, A = h, From = from, To = Math.Min(nk, from + HubChunkKeys) });
                }
            }

            var found = new List<Index2i>[items.Count];
            var apartAt = new int[items.Count];
            bool needStamp = partN != null && partN.OutBoxOwner != null;
            int outLen = partN != null ? partN.OutlierIndices.Length : 0;

            gParallel.ForRange(items.Count, () => new SkipQueryScratch(needStamp ? outLen : 0), (itemIdx, sc) => {
                RoundingHubItem it = items[itemIdx];
                List<Index2i> local = null;
                int apartHere = 0;
                switch (it.Kind) {
                    case 0: {
                        if (partN == null) {
                            treeN.SelfPairs(tasksN[it.A], (i, j) => {
                                test_hub_pair(tris, withoutHub[i], withoutHub[j], triAxes, ref local, ref apartHere);
                                return true;
                            });
                        } else {
                            int[] normIdx = partN.NormalIndices;
                            partN.NormTree.SelfPairs(tasksN[it.A], (ni, nj) => {
                                test_hub_pair(tris, withoutHub[normIdx[ni]], withoutHub[normIdx[nj]], triAxes, ref local, ref apartHere);
                                return true;
                            });
                        }
                        break;
                    }
                    case 5: {
                        int[] normIdx = partN.NormalIndices;
                        int[] outIdx = partN.OutlierIndices;
                        AxisAlignedBox3d[] outBoxes = partN.OutlierBoxes;
                        double[] outAxes = partN.OutlierAxes;
                        for (int oi = it.From; oi < it.To; ++oi) {
                            int ki = withoutHub[outIdx[oi]];
                            sc.NormHits.Clear();
                            if (check)
                                partN.NormTree.Query(outBoxes[oi], sc.NormHits);
                            else
                                partN.NormTree.QueryAgainstAxes(outBoxes[oi], outAxes, TriangleSeparatingAxes.Stride * oi, sc.NormHits);
                            for (int h = 0; h < sc.NormHits.Count; ++h) {
                                int kj = withoutHub[normIdx[sc.NormHits[h]]];
                                if (check) {
                                    AxisAlignedBox3d bb = triBoxes[kj];
                                    if (TriangleSeparatingAxes.BoxApart(outAxes, TriangleSeparatingAxes.Stride * oi, bb.Min.x, bb.Min.y, bb.Min.z, bb.Max.x, bb.Max.y, bb.Max.z)) {
                                        Index3i ia = Mesh.GetTriangle(tris[ki]), ib = Mesh.GetTriangle(tris[kj]);
                                        Triangle3d A = triangle(ia), B = triangle(ib);
                                        if (tris[ki] < tris[kj] ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A))
                                            throw new InvalidOperationException("MeshRoundingRepair: box apart along a separating axis intersects");
                                        continue;
                                    }
                                }
                                test_hub_pair(tris, ki, kj, triAxes, ref local, ref apartHere);
                            }
                        }
                        break;
                    }
                    case 6: {
                        int[] outIdx = partN.OutlierIndices;
                        for (int q = it.From; q < it.To; ++q) {
                            long pr = ooCandsN[q];
                            int ki = withoutHub[outIdx[(int)(pr >> 32)]], kj = withoutHub[outIdx[(int)(uint)pr]];
                            test_hub_pair(tris, ki, kj, triAxes, ref local, ref apartHere);
                        }
                        break;
                    }
                    case 7: {
                        // skip == true: non-exact withoutHub -> withoutHub
                        if (partN != null) {
                            int[] normIdx = partN.NormalIndices;
                            int[] outIdx = partN.OutlierIndices;
                            int[] outSlotOf = partN.OutlierSlotOf;
                            AxisAlignedBox3d[] outBoxes = partN.OutlierBoxes;
                            double[] outAxes = partN.OutlierAxes;
                            for (int pos = it.From; pos < it.To; ++pos) {
                                int wi = noHubNonExact[pos];
                                int ki = withoutHub[wi];
                                int ta = tris[ki];
                                int oi = outSlotOf[wi];
                                if (partN.NormTree != null) {
                                    sc.NormHits.Clear();
                                    if (oi >= 0 && !check)
                                        partN.NormTree.QueryAgainstAxes(outBoxes[oi], outAxes, TriangleSeparatingAxes.Stride * oi, sc.NormHits);
                                    else
                                        partN.NormTree.Query(triBoxes[ki], sc.NormHits);
                                    for (int h = 0; h < sc.NormHits.Count; ++h) {
                                        int kj = withoutHub[normIdx[sc.NormHits[h]]];
                                        int tb = tris[kj];
                                        if (tb == ta || (tb < ta && isExact[kj] == false)) continue;
                                        if (check && oi >= 0) {
                                            AxisAlignedBox3d bb = triBoxes[kj];
                                            if (TriangleSeparatingAxes.BoxApart(outAxes, TriangleSeparatingAxes.Stride * oi, bb.Min.x, bb.Min.y, bb.Min.z, bb.Max.x, bb.Max.y, bb.Max.z)) {
                                                Index3i ia = Mesh.GetTriangle(ta), ib = Mesh.GetTriangle(tb);
                                                Triangle3d A = triangle(ia), B = triangle(ib);
                                                if (ta < tb ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A))
                                                    throw new InvalidOperationException("MeshRoundingRepair: box apart along a separating axis intersects");
                                                continue;
                                            }
                                        }
                                        test_hub_pair(tris, ki, kj, triAxes, ref local, ref apartHere);
                                    }
                                }
                                if (partN.OutTree != null) {
                                    sc.OutHits.Clear();
                                    partN.QueryOutliers(triBoxes[ki], sc.RawOut, sc.SeenStamp, ref sc.Stamp, sc.OutHits, filterBoxApart: !check);
                                    for (int h = 0; h < sc.OutHits.Count; ++h) {
                                        int oj = sc.OutHits[h];
                                        int kj = withoutHub[outIdx[oj]];
                                        int tb = tris[kj];
                                        if (tb == ta || (tb < ta && isExact[kj] == false)) continue;
                                        if (check) {
                                            AxisAlignedBox3d ba = triBoxes[ki];
                                            if (TriangleSeparatingAxes.BoxApart(outAxes, TriangleSeparatingAxes.Stride * oj, ba.Min.x, ba.Min.y, ba.Min.z, ba.Max.x, ba.Max.y, ba.Max.z)) {
                                                Index3i ia = Mesh.GetTriangle(ta), ib = Mesh.GetTriangle(tb);
                                                Triangle3d A = triangle(ia), B = triangle(ib);
                                                if (ta < tb ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A))
                                                    throw new InvalidOperationException("MeshRoundingRepair: box apart along a separating axis intersects");
                                                continue;
                                            }
                                        }
                                        test_hub_pair(tris, ki, kj, triAxes, ref local, ref apartHere);
                                    }
                                }
                            }
                        } else {
                            for (int pos = it.From; pos < it.To; ++pos) {
                                int ki = withoutHub[noHubNonExact[pos]];
                                int ta = tris[ki];
                                sc.NormHits.Clear();
                                treeN.Query(triBoxes[ki], sc.NormHits);
                                for (int h = 0; h < sc.NormHits.Count; ++h) {
                                    int kj = withoutHub[sc.NormHits[h]];
                                    int tb = tris[kj];
                                    if (tb == ta || (tb < ta && isExact[kj] == false)) continue;
                                    test_hub_pair(tris, ki, kj, triAxes, ref local, ref apartHere);
                                }
                            }
                        }
                        break;
                    }
                    case 1: {
                        // hub group (all if !skip, non-exact if skip) vs withoutHub
                        List<int> mine = skip ? groupNonExact[it.A] : members[it.A];
                        if (partN != null) {
                            int[] normIdx = partN.NormalIndices;
                            int[] outIdx = partN.OutlierIndices;
                            for (int pos = it.From; pos < it.To; ++pos) {
                                int ki = mine[pos];
                                AxisAlignedBox3d qBox = triBoxes[ki];
                                if (partN.NormTree != null) {
                                    sc.NormHits.Clear();
                                    bool useQAxes = false;
                                    if (triAxes != null) {
                                        Triangle3d T = triangle(Mesh.GetTriangle(tris[ki]));
                                        useQAxes = OutlierBoxPartition.IsSlantedThin(ref qBox, T.V0, T.V1, T.V2);
                                    }
                                    if (useQAxes && !check)
                                        partN.NormTree.QueryAgainstAxes(qBox, triAxes, TriangleSeparatingAxes.Stride * ki, sc.NormHits);
                                    else
                                        partN.NormTree.Query(qBox, sc.NormHits);
                                    for (int h = 0; h < sc.NormHits.Count; ++h) {
                                        int kj = withoutHub[normIdx[sc.NormHits[h]]];
                                        if (check && useQAxes) {
                                            AxisAlignedBox3d bb = triBoxes[kj];
                                            if (TriangleSeparatingAxes.BoxApart(triAxes, TriangleSeparatingAxes.Stride * ki, bb.Min.x, bb.Min.y, bb.Min.z, bb.Max.x, bb.Max.y, bb.Max.z)) {
                                                Index3i ia = Mesh.GetTriangle(tris[ki]), ib = Mesh.GetTriangle(tris[kj]);
                                                Triangle3d A = triangle(ia), B = triangle(ib);
                                                if (tris[ki] < tris[kj] ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A))
                                                    throw new InvalidOperationException("MeshRoundingRepair: box apart along a separating axis intersects");
                                                continue;
                                            }
                                        }
                                        test_hub_pair(tris, ki, kj, triAxes, ref local, ref apartHere);
                                    }
                                }
                                if (partN.OutTree != null) {
                                    sc.OutHits.Clear();
                                    partN.QueryOutliers(qBox, sc.RawOut, sc.SeenStamp, ref sc.Stamp, sc.OutHits, filterBoxApart: !check);
                                    for (int h = 0; h < sc.OutHits.Count; ++h) {
                                        int oj = sc.OutHits[h];
                                        int kj = withoutHub[outIdx[oj]];
                                        if (check) {
                                            if (TriangleSeparatingAxes.BoxApart(partN.OutlierAxes, TriangleSeparatingAxes.Stride * oj, qBox.Min.x, qBox.Min.y, qBox.Min.z, qBox.Max.x, qBox.Max.y, qBox.Max.z)) {
                                                Index3i ia = Mesh.GetTriangle(tris[ki]), ib = Mesh.GetTriangle(tris[kj]);
                                                Triangle3d A = triangle(ia), B = triangle(ib);
                                                if (tris[ki] < tris[kj] ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A))
                                                    throw new InvalidOperationException("MeshRoundingRepair: box apart along a separating axis intersects");
                                                continue;
                                            }
                                        }
                                        test_hub_pair(tris, ki, kj, triAxes, ref local, ref apartHere);
                                    }
                                }
                            }
                        } else {
                            for (int pos = it.From; pos < it.To; ++pos) {
                                int ki = mine[pos];
                                sc.NormHits.Clear();
                                treeN.Query(triBoxes[ki], sc.NormHits);
                                for (int h = 0; h < sc.NormHits.Count; ++h)
                                    test_hub_pair(tris, ki, withoutHub[sc.NormHits[h]], triAxes, ref local, ref apartHere);
                            }
                        }
                        break;
                    }
                    case 8: {
                        // skip == true: non-exact withoutHub -> exact triangles in hub group it.A
                        TriangleBoxTree targetTree = treeG[it.A];
                        List<int> targetMembers = members[it.A];
                        for (int pos = it.From; pos < it.To; ++pos) {
                            int ki = withoutHub[noHubNonExact[pos]];
                            sc.NormHits.Clear();
                            targetTree.Query(triBoxes[ki], sc.NormHits);
                            for (int h = 0; h < sc.NormHits.Count; ++h) {
                                int kj = targetMembers[sc.NormHits[h]];
                                if (isExact[kj] == false) continue;
                                test_hub_pair(tris, ki, kj, triAxes, ref local, ref apartHere);
                            }
                        }
                        break;
                    }
                    case 2:
                    case 9: {
                        // hub group it.A -> hub group it.B (Kind 9: skip == true reverse direction, exact in it.B only)
                        List<int> mine = (skip || it.Kind == 9) ? groupNonExact[it.A] : members[it.A];
                        TriangleBoxTree targetTree = treeG[it.B];
                        List<int> targetMembers = members[it.B];
                        bool exactTargetOnly = it.Kind == 9;
                        for (int pos = it.From; pos < it.To; ++pos) {
                            int ki = mine[pos];
                            Index3i ia = Mesh.GetTriangle(tris[ki]);
                            sc.NormHits.Clear();
                            targetTree.Query(triBoxes[ki], sc.NormHits);
                            for (int h = 0; h < sc.NormHits.Count; ++h) {
                                int kj = targetMembers[sc.NormHits[h]];
                                if (exactTargetOnly && isExact[kj] == false) continue;
                                if (shared_hub_raw(ia, Mesh.GetTriangle(tris[kj]), hubIndex) >= 0) continue;
                                test_hub_pair(tris, ki, kj, triAxes, ref local, ref apartHere);
                            }
                        }
                        break;
                    }
                    case 3: {
                        int[] star = starTris[it.A];
                        long[] keys = starKeys[it.A];
                        for (int q = it.From; q < it.To; ++q) {
                            int ki = star[(int)(keys[q] >> 32)], kj = star[(int)(uint)keys[q]];
                            if (skip && isExact[ki] && isExact[kj]) continue;
                            if (shared_hub_raw(Mesh.GetTriangle(tris[ki]), Mesh.GetTriangle(tris[kj]), hubIndex) != it.A) continue;
                            test_hub_pair(tris, ki, kj, triAxes, ref local, ref apartHere);
                        }
                        break;
                    }
                    default: {
                        int[] star = starTris[it.A];
                        for (int i = it.From; i < it.To; ++i) {
                            int ki = star[i];
                            bool exI = skip && isExact[ki];
                            Index3i ia = Mesh.GetTriangle(tris[ki]);
                            for (int j = i + 1; j < star.Length; ++j) {
                                int kj = star[j];
                                if (exI && isExact[kj]) continue;
                                if (shared_hub_raw(ia, Mesh.GetTriangle(tris[kj]), hubIndex) != it.A) continue;
                                test_hub_pair(tris, ki, kj, triAxes, ref local, ref apartHere);
                            }
                        }
                        break;
                    }
                }
                found[itemIdx] = local;
                apartAt[itemIdx] = apartHere;
            });

            if (triAxes != null) {
                long apart = 0;
                for (int k = 0; k < apartAt.Length; ++k)
                    apart += apartAt[k];
                AxisApartPairs += apart;
            }
            var pairs = new List<Index2i>();
            for (int k = 0; k < found.Length; ++k)
                if (found[k] != null)
                    pairs.AddRange(found[k]);
            pairs.Sort((x, y) => x.a != y.a ? x.a.CompareTo(y.a) : x.b.CompareTo(y.b));
            return pairs;
        }

        [MethodImpl(JitHints.Optimize)]
        List<Index2i> intersecting_pairs_of_changed()
        {
            var pairs = new List<Index2i>();
            foreach (Index2i p in lastPairs)
                if (pairsStale.Contains(p.a) == false && pairsStale.Contains(p.b) == false)
                    pairs.Add(p);
            var changedTris = new List<int>();
            foreach (int t in pairsStale)
                if (Mesh.IsTriangle(t))
                    changedTris.Add(t);
            changedTris.Sort();
            int[] tris = treeTids.ToArray();
            var found = new List<Index2i>[changedTris.Count];
            gParallel.ForRangeSmall(changedTris.Count, (k) => {
                int ta = changedTris[k];
                Index3i ia = Mesh.GetTriangle(ta);
                Triangle3d A = triangle(ia);
                if (ExactTriangleIntersection.IsDegenerate(ref A))
                    return;
                List<Index2i> local = null;
                tree.Query(box(ia), (i) => {
                    int tb = tris[i];
                    // (a pair of two changed triangles once, from the smaller one)
                    if (tb == ta || (tb < ta && pairsStale.Contains(tb))) return;
                    Index3i ib = Mesh.GetTriangle(tb);
                    Triangle3d B = triangle(ib);
                    if (ExactTriangleIntersection.IsDegenerate(ref B)) return;
                    // (the smaller id first, as in intersecting_pairs_all)
                    bool hit = ta < tb ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A);
                    if (hit) {
                        if (local == null) local = new List<Index2i>();
                        local.Add(new Index2i(Math.Min(ta, tb), Math.Max(ta, tb)));
                    }
                });
                found[k] = local;
            });
            foreach (List<Index2i> local in found)
                if (local != null)
                    pairs.AddRange(local);
            pairs.Sort((x, y) => x.a != y.a ? x.a.CompareTo(y.a) : x.b.CompareTo(y.b));
            return pairs;
        }

        [MethodImpl(JitHints.Optimize)]
        List<int> degenerate_triangles()
        {
            // (one block: a serial scan, without the marks)
            if (triangle_blocks(Mesh) <= 1) {
                var few = new List<int>();
                foreach (int tid in Mesh.TriangleIndices())
                    if (is_bad(tid))
                        few.Add(tid);
                return few;
            }
            // (the test per triangle in parallel, read only: no proposed edit is pending, movedV = -1; the list in id
            // order, as a serial scan)
            var isBad = new bool[Mesh.MaxTriangleID];
            for_triangles(Mesh, (tid) => isBad[tid] = is_bad(tid));
            var list = new List<int>();
            for (int tid = 0; tid < isBad.Length; ++tid)
                if (isBad[tid])
                    list.Add(tid);
            return list;
        }


        // ---- edits: proposed as triangles removed and triangles added (and one moved vertex) ----

        readonly List<int> removed = new List<int>();
        readonly List<Index3i> added = new List<Index3i>();
        readonly List<int> addedFrom = new List<int>();     // the removed triangle an added one replaces, or -1
        readonly List<int> scratch = new List<int>();
        // the neighbours of an ordered query that pass the filters, tested in ascending id (reused)
        readonly List<int> toTest = new List<int>();

        // The order of the new side's tests (#1630, owner 2026-12-08, option (A) of #2378 section 7): an added triangle with a
        // corner at a hub of this Apply (a vertex with at least MeshRepairMetrics.HubDegree edges when Apply starts) tests its
        // box neighbours in ascending triangle id, not in the order of the box tree. The decision of improves reads only the
        // count of intersections, so it does not depend on the order; the number of exact tests made before the early exit
        // of a rejected evaluation does, and since #2380 (b2) those tests are part of the effort. With a fixed order the
        // effort no longer depends on how the neighbours are found, so that a faster search of a hub's star (O3b) can give
        // the same count, the same stop and the same mesh
        bool[] hubAtStart;
        bool useCanonicalOrder = true;
        // for tests: the queries of the last Apply whose neighbours were put in ascending id
        internal long CanonicalOrderQueries;
        long hubQueries;
        // for tests: Apply on this thread keeps the order of the box tree (the order before the canonical order)
        [ThreadStatic] internal static bool NoCanonicalOrderOnThisThread;
        // for tests: Apply on this thread reverses the neighbours of a query with a hub corner before they are ordered (a
        // different order from the search: the canonical order must give the same effort and the same result)
        [ThreadStatic] internal static bool ReverseHubQueriesOnThisThread;
        // for tests: where set, every exact test of a query with a hub corner appends (the query's number in the Apply, the
        // neighbour's id), in the order the tests are made
        [ThreadStatic] internal static List<Index2i> HubQueryTestsOnThisThread;
        // for tests: where set, every ordered query appends its added triangle's corners
        [ThreadStatic] internal static List<Index3i> OrderedQueriesOnThisThread;

        // for tests: the hubs of the canonical order on this thread are the vertices with at least this many edges (0: HubDegree);
        // the star filter and the added pairs keep HubDegree
        [ThreadStatic] internal static int OrderHubDegreeOnThisThread;

        // the vertices with at least HubDegree edges, or null if there is none
        bool[] hub_vertices()
        {
            bool[] hub = null;
            int n = Mesh.MaxVertexID;
            int degree = OrderHubDegreeOnThisThread > 0 ? OrderHubDegreeOnThisThread : gs.MeshRepairMetrics.HubDegree;
            for (int v = 0; v < n; ++v)
                if (Mesh.IsVertex(v) && Mesh.GetVtxEdgeCount(v) >= degree) {
                    if (hub == null)
                        hub = new bool[n];
                    hub[v] = true;
                }
            return hub;
        }

        // for tests: v is a hub of the last Apply
        internal bool IsHubOfThisApplyForTests(int v) { return hubAtStart != null && v >= 0 && v < hubAtStart.Length && hubAtStart[v]; }

        // a corner of t is a hub of this Apply (the edits add no vertices: every id is below the length, checked anyway)
        bool has_hub_corner(Index3i t)
        {
            bool[] hub = hubAtStart;
            return hub != null && ((t.a < hub.Length && hub[t.a]) || (t.b < hub.Length && hub[t.b]) || (t.c < hub.Length && hub[t.c]));
        }

        void begin_edit()
        {
            snapshot_before_edit();
            removed.Clear(); added.Clear(); addedFrom.Clear(); addedIds.Clear();
            movedV = movedV2 = -1;
            vanishing = -1;
        }

        // intersecting pairs and degenerate triangles among the removed triangles and their neighbours, with
        // the current geometry, against the same for the added triangles with the proposed geometry: true if
        // neither count grows and their sum drops, and no added triangle turns over
        long cacheVersion = -1;
        int cacheOldI;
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
        long meshEdits;
        long partnersAt = -1;
        // the accepted edit's intersecting pairs from the new loop: (added index, current triangle id) or (added index,
        // ~other added index); valid for the mesh at recordAt
        readonly List<Index2i> recordPairs = new List<Index2i>();
        bool recordPending;
        long recordAt;
        // for tests: improves reads no partner lists on this thread (the old loop, as before; the reference of the cross-check)
        [ThreadStatic] internal static bool NoPartnerListsOnThisThread;
        bool usePartners = true;
        // for tests: the evaluations whose old side came from the partner lists, and those the old loop computed, in the last Apply
        internal long PartnerOldSides, LoopOldSides;
        // for tests: the accepted edits whose old side was the cached one of the evaluation before (the same removed
        // triangles, the mesh unchanged: that evaluation was rejected), in the last Apply
        internal long CachedAccepts;
        bool lastEvalCached;

        void add_partner(int a, int b)
        {
            List<int> list;
            if (partners.TryGetValue(a, out list) == false)
                partners[a] = list = new List<int>();
            list.Add(b);
        }

        // the partner lists of the current mesh from its intersecting pairs (with CheckOnThisThread: the maintained lists
        // must be these, where they were known)
        void set_partners(List<Index2i> pairs)
        {
            if (usePartners == false)
                return;
            if (check && partnersAt == meshEdits) {
                long n = 0;
                foreach (var kv in partners)
                    n += kv.Value.Count;
                bool same = n == 2L * pairs.Count;
                foreach (Index2i p in pairs) {
                    List<int> l;
                    if (same && (partners.TryGetValue(p.a, out l) == false || l.Contains(p.b) == false))
                        same = false;
                }
                if (same == false)
                    throw new InvalidOperationException("MeshRoundingRepair: the maintained partner lists differ from a pair search");
            }
            partners.Clear();
            foreach (Index2i p in pairs) {
                add_partner(p.a, p.b);
                add_partner(p.b, p.a);
            }
            partnersAt = meshEdits;
        }

        // the id of the current triangle t (its corners in this cyclic order), or -1; found from its edge whose smaller
        // vertex id has the fewest edges (not through a hub's edge list)
        int find_triangle(Index3i t)
        {
            int best = -1, bestCount = int.MaxValue;
            for (int k = 0; k < 3; ++k) {
                int u = t[k], w = t[(k + 1) % 3];
                int c = Mesh.IsVertex(Math.Min(u, w)) ? Mesh.GetVtxEdgeCount(Math.Min(u, w)) : int.MaxValue;
                if (c < bestCount) { bestCount = c; best = k; }
            }
            if (best < 0)
                return -1;
            int eid = Mesh.FindEdge(t[best], t[(best + 1) % 3]);
            if (eid < 0)
                return -1;
            Index2i et = Mesh.GetEdgeT(eid);
            for (int k = 0; k < 2; ++k) {
                int tid = k == 0 ? et.a : et.b;
                if (tid < 0 || Mesh.IsTriangle(tid) == false)
                    continue;
                Index3i x = Mesh.GetTriangle(tid);
                if (x == t || x == new Index3i(t.b, t.c, t.a) || x == new Index3i(t.c, t.a, t.b))
                    return tid;
            }
            return -1;
        }

        // the edit improves accepted was applied (commit_drift): the removed triangles leave the lists, the added ones come in
        // with the pairs the new loop found. Without that record (the Script, or lists unknown when it was evaluated) or with
        // an added triangle not found, the lists are unknown from here on
        void commit_partners()
        {
            if (partnersAt < 0)
                return;
            if (recordPending == false || recordAt != partnersAt) {
                partnersAt = -1;
                recordPending = false;
                return;
            }
            recordPending = false;
            var ids = new int[added.Count];
            for (int i = 0; i < added.Count; ++i) {
                ids[i] = find_triangle(added[i]);
                if (ids[i] < 0) {
                    partnersAt = -1;
                    return;
                }
            }
            foreach (int r in removed) {
                List<int> list;
                if (partners.TryGetValue(r, out list) == false)
                    continue;
                foreach (int x in list) {
                    List<int> other;
                    if (x != r && partners.TryGetValue(x, out other))
                        other.Remove(r);
                }
                partners.Remove(r);
            }
            foreach (Index2i p in recordPairs) {
                int a = ids[p.a], b = p.b >= 0 ? p.b : ids[~p.b];
                add_partner(a, b);
                add_partner(b, a);
            }
            partnersAt = meshEdits;
        }

        long evaluations, maxEvaluations;
        // the box neighbours the evaluations are charged for (#2478 lever 2): per query of an added triangle, those the edit does not
        // remove and the star filter does not take (the box-tree path also counts the taken ones); the old side counts none
        long enumeratedNeighbours;
        // the effort counted against the budget (#2380, owner 2026-12-07: option (b2), see the design note in PR #2378): the
        // exact pair tests the evaluations made (ExactPairTests, without the tests of CheckOnThisThread) plus the box neighbours
        // they enumerated divided by NeighbourWeight. Before #2380 every enumerated neighbour counted as one pair test; most are
        // not tested since the partner lists and the star filters (O2, O3a, O3c), and the fan caps of #1630 reached the budget
        // with work that was not done. The enumeration still counts, at 1/16, so that its time stays bounded
        long pairTests { get { return ExactPairTests + enumeratedNeighbours / NeighbourWeight + scanUnits / scan_weight(); } }
        internal const long NeighbourWeight = 16;
        // the scan charge (#2478 lever B, owner 2026-12-09): a hub query answered by the hub index or the batch lists the star of
        // its hub by a structure whose work the neighbours it keeps do not show (a search of the sorted azimuth ranges, the wide and
        // the changed wedges). It is charged by a quantity of the mesh, not of the structure: the vertex-star size of the hub
        // (Mesh.GetVtxEdgeCount, the triangles at it before the edit), once per added triangle the query answers, in units
        // that count 1 / ScanWeight pair tests each. So the charge is the same for every way of listing the star (the index, the
        // batch, a different tree or sort), and a change of the structure moves the time, not the stop
        internal const long ScanWeight = 1024;
        // for tests: a weight in place of ScanWeight on this thread (0: ScanWeight)
        [ThreadStatic] internal static long ScanWeightOnThisThread;
        static long scan_weight() { return ScanWeightOnThisThread > 0 ? ScanWeightOnThisThread : ScanWeight; }
        long scanUnits;
        internal long ScanUnits { get { return scanUnits; } }
        // (diagnostics of the effort limit, RC4a of docs/internal/research/BOOLEAN_TRIAGE_2026-11.md: the evaluations and the effort of
        // the last Apply, the evaluation cap, and which of the two limits stopped the repair)
        internal long Evaluations { get { return evaluations; } }

        void reset_effort()
        {
            FarPairs = 0;
            ExactPairTests = ExactPairTestsOld = ExactPairTestsAdded = 0;
            CountRejections = CountRejectionTests = CountRejectionFewestTests = 0;
            WitnessTests = WitnessHits = WitnessExits = TieExits = 0;
            BlockerTests = BlockerHits = 0;
            blockers.Clear();
            refusedInARow = blockedEnough = 0;
            useBlockers = NoBlockersOnThisThread == false && legacyEffort == false;
            Array.Clear(CountRejectionRatios, 0, CountRejectionRatios.Length);
            enumeratedNeighbours = 0;
            scanUnits = 0;
        }

        // #2763: the budget of the defects at the start, per part (PairTestsMaxParts): the defects grouped by connected component, the sum of
        // pair_budget over the (at most PairTestsMaxParts) groups that add most, at most MaxPairTests times PairTestsMaxGrowth. One group: pair_budget of all
        long part_pair_budget(List<Index2i> pairs, List<int> bad)
        {
            long all = pairs.Count + bad.Count + InitialFalseContacts;
            long whole = pair_budget(MaxPairTests, PairTestsDefectScale, PairTestsMaxGrowth, all);
            if (PairTestsMaxParts <= 1 || all == 0 || MaxPairTests <= 0)
                return whole;
            int n = Mesh.MaxTriangleID;
            var comp = new int[n];
            for (int i0 = 0; i0 < n; ++i0)
                comp[i0] = -1;
            int nc = 0;
            foreach (List<int> c in connected_components(Mesh)) {
                foreach (int t in c)
                    comp[t] = nc;
                ++nc;
            }
            if (nc <= 1)
                return whole;
            var parent = new int[nc];
            for (int i = 0; i < nc; ++i)
                parent[i] = i;
            int find(int x) { while (parent[x] != x) { parent[x] = parent[parent[x]]; x = parent[x]; } return x; }
            // (the smaller root wins: the group is named by its smallest component)
            void join(int a, int b) { a = find(a); b = find(b); if (a < b) parent[b] = a; else if (b < a) parent[a] = b; }
            int of_tri(int t) { return t >= 0 && t < n ? comp[t] : -1; }
            foreach (Index2i pr in pairs) {
                int a = of_tri(pr.a), b = of_tri(pr.b);
                if (a >= 0 && b >= 0)
                    join(a, b);
            }
            // (a false contact does not join parts: the sheets it touches are separate work, each with its own defects; it is a defect of every part it touches. Joining them lost 2 of 87 prism pairs, #2763)
            List<List<int>> contactComps = null;
            if (InitialFalseContacts > 0 && atPosition != null) {
                contactComps = new List<List<int>>();
                foreach (List<int> g in false_contacts()) {
                    var cs = new List<int>();
                    foreach (int v in g) {
                        foreach (int tt in Mesh.VtxTrianglesItr(v)) {
                            int a = of_tri(tt);
                            if (a >= 0 && cs.Contains(a) == false)
                                cs.Add(a);
                        }
                    }
                    if (cs.Count > 0)
                        contactComps.Add(cs);
                }
            }
            var counts = new long[nc];
            foreach (Index2i pr in pairs) {
                int a = of_tri(pr.a);
                if (a >= 0) ++counts[find(a)];
            }
            foreach (int t in bad) {
                int a = of_tri(t);
                if (a >= 0) ++counts[find(a)];
            }
            // (a contact is a defect of every part it touches: which vertex lists first does not matter)
            if (contactComps != null) {
                foreach (List<int> cs in contactComps) {
                    var seen = new List<int>();
                    foreach (int a in cs) {
                        int r = find(a);
                        if (seen.Contains(r) == false) {
                            seen.Add(r);
                            ++counts[r];
                        }
                    }
                }
            }
            var tris = new long[nc];
            for (int t = 0; t < n; ++t)
                if (comp[t] >= 0) ++tris[find(comp[t])];
            var roots = new List<int>();
            for (int i = 0; i < nc; ++i)
                if (counts[i] > 0)
                    roots.Add(i);
            if (roots.Count <= 1)
                return whole;
            // (a group with few triangles adds only its share: debris far from the real defects must not raise the budget; the groups are ranked by what
            // they add, so the cap takes the largest contributions and the sum does not depend on how the parts are numbered)
            var add = new double[nc];
            foreach (int r in roots) {
                double share = PairTestsPartTriangles > 0 ? Math.Min(1.0, tris[r] / PairTestsPartTriangles) : 1.0;
                add[r] = (double)pair_budget(MaxPairTests, PairTestsDefectScale, PairTestsMaxGrowth, counts[r]) * share;
            }
            roots.Sort((x, y) => add[y] != add[x] ? add[y].CompareTo(add[x]) : x.CompareTo(y));
            decimal sum = 0;
            for (int i = 0; i < roots.Count && i < PairTestsMaxParts; ++i)
                sum += (decimal)add[roots[i]];
            // (never below the budget of all defects in one, and never above the most one group can reach, as pair_budget grows it: MaxPairTests times
            // PairTestsMaxGrowth, or MaxPairTests where the growth is off (scale or growth not usable). The most that a repair that cannot finish
            // spends in all stays as before, #2763)
            double mult = PairTestsDefectScale > 0 && PairTestsDefectScale < 9.2e18 && PairTestsMaxGrowth > 1 ? PairTestsMaxGrowth : 1.0;
            double reach = (double)MaxPairTests * mult;
            decimal ceiling = reach >= 7e28 || double.IsNaN(reach) ? 7e28m : (decimal)reach;
            sum = Math.Min(sum, ceiling);
            return (long)Math.Min(Math.Max(sum, whole), long.MaxValue);
        }

        // MaxPairTests times min(max(1, defects / scale), maxGrowth), at most long.MaxValue; MaxPairTests where scale is not
        // positive or maxGrowth not above 1
        internal static long pair_budget(long maxPairTests, double scale, double maxGrowth, long defects)
        {
            if (!(scale > 0) || !(maxGrowth > 1) || defects <= scale || maxPairTests <= 0)
                return maxPairTests;
            double b = maxPairTests * Math.Min(defects / scale, maxGrowth);
            return b >= long.MaxValue ? long.MaxValue : Math.Max(maxPairTests, (long)b);
        }
        internal long MaxEvaluations { get { return maxEvaluations; } }
        internal long PairTests { get { return pairTests; } }
        internal long EnumeratedNeighbours { get { return enumeratedNeighbours; } }
        internal bool StoppedByPairTests;
        // editDrift = drift; false (and the smallest rejected drift updated) if it is beyond the bound or not a number
        bool within_bound(double drift, double bound)
        {
            editDrift = drift;
            if (!(drift <= bound)) {
                if (drift < SmallestRejectedDrift)
                    SmallestRejectedDrift = drift;
                return false;
            }
            return true;
        }

        // the bound of triangle t with its corners at the given positions
        double triangle_bound(int t, Vector3d p0, Vector3d p1, Vector3d p2)
        {
            double far = Math.Max(p0.Distance(refAnchor[3 * t]), Math.Max(p1.Distance(refAnchor[3 * t + 1]), p2.Distance(refAnchor[3 * t + 2])));
            return refCarry[t] + far;
        }

        // the bound of a ghost with v (and gone, a vertex vanishing into v, or -1) at p
        double ghost_bound(Ghost g, int v, int gone, Vector3d p)
        {
            // (the second moved vertex of a joint move at its proposed position as well: movedV2 is -1 for every other edit)
            Vector3d p0 = (g.at.a == v || g.at.a == gone) ? p : (g.at.a == movedV2) ? movedPos2 : Mesh.GetVertex(g.at.a);
            Vector3d p1 = (g.at.b == v || g.at.b == gone) ? p : (g.at.b == movedV2) ? movedPos2 : Mesh.GetVertex(g.at.b);
            Vector3d p2 = (g.at.c == v || g.at.c == gone) ? p : (g.at.c == movedV2) ? movedPos2 : Mesh.GetVertex(g.at.c);
            return g.carry + Math.Max(p0.Distance(g.a0), Math.Max(p1.Distance(g.a1), p2.Distance(g.a2)));
        }

        // the largest bound of the ghosts at u with v (and gone) at p; 0 without ghosts
        double ghosts_bound(int u, int v, int gone, Vector3d p)
        {
            double most = 0;
            List<Ghost> list;
            if (u >= 0 && ghostsAt.TryGetValue(u, out list))
                foreach (Ghost g in list)
                    if (g.lost == false)
                        most = Math.Max(most, ghost_bound(g, v, gone, p));
            return most;
        }

        // the drift of the proposed edit (removed, added; movedV, movedPos, vanishing), see the class comment. A
        // displacement edit (a vertex is moved: try_move, try_collapse): the largest bound of the triangles that keep
        // their reference (each added triangle is the removed one it comes from, corner for corner), of the triangles
        // that collapse (they become ghosts) and of the ghosts at the moved and the vanishing vertex, all at the new
        // position. Any other edit: the largest bound of the removed triangles and of the ghosts it loses (those on a
        // vertex or an edge that is none of the mesh afterwards), plus the edit's own bound, step
        double proposed_drift(double step)
        {
            editGhosts.Clear(); editLost.Clear();
            editMoves = movedV >= 0;
            editKept = movedV; editGone = vanishing; editKept2 = movedV2;
            editKeptMoved = editMoves && movedPos != Mesh.GetVertex(movedV);
            double most = 0;
            if (editMoves) {
                editKeptRef.Clear();
                for (int i = 0; i < removed.Count; ++i)
                    editKeptRef.Add(false);
                for (int i = 0; i < added.Count; ++i) {
                    Index3i tv = added[i];
                    editKeptRef[addedFrom[i]] = true;
                    most = Math.Max(most, triangle_bound(removed[addedFrom[i]], pos(tv.a), pos(tv.b), pos(tv.c)));
                }
                for (int i = 0; i < removed.Count; ++i) {
                    if (editKeptRef[i])
                        continue;
                    int t = removed[i];
                    Index3i tv = Mesh.GetTriangle(t);
                    var g = new Ghost {
                        at = new Index3i(tv.a == vanishing ? movedV : tv.a, tv.b == vanishing ? movedV : tv.b, tv.c == vanishing ? movedV : tv.c),
                        a0 = refAnchor[3 * t], a1 = refAnchor[3 * t + 1], a2 = refAnchor[3 * t + 2], carry = refCarry[t] };
                    editGhosts.Add(g);
                    most = Math.Max(most, ghost_bound(g, movedV, -1, movedPos));
                }
                most = Math.Max(most, Math.Max(ghosts_bound(movedV, movedV, vanishing, movedPos), ghosts_bound(vanishing, movedV, vanishing, movedPos)));
                // (a joint move: the ghosts at the second vertex as well)
                if (movedV2 >= 0)
                    most = Math.Max(most, ghosts_bound(movedV2, movedV, vanishing, movedPos));
                // (a step that is not a number, eg from a position that is not finite, rejects the edit)
                return (step >= 0) ? most : double.NaN;
            }
            editRemovedSet.Clear(); editCorners.Clear();
            foreach (int t in removed) {
                Index3i tv = Mesh.GetTriangle(t);
                editRemovedSet.Add(t);
                editCorners.Add(tv.a); editCorners.Add(tv.b); editCorners.Add(tv.c);
                most = Math.Max(most, triangle_bound(t, Mesh.GetVertex(tv.a), Mesh.GetVertex(tv.b), Mesh.GetVertex(tv.c)));
            }
            foreach (int v in editCorners) {
                List<Ghost> list;
                if (ghostsAt.TryGetValue(v, out list) == false)
                    continue;
                foreach (Ghost g in list) {
                    if (g.lost || editLost.Contains(g) || stays(g, editRemovedSet))
                        continue;
                    editLost.Add(g);
                    most = Math.Max(most, ghost_bound(g, -1, -1, Vector3d.Zero));
                }
            }
            return most + step;
        }

        // is the vertex or edge that ghost g lies on still one of the mesh after the proposed edit: its vertices in an
        // added triangle or in a triangle that is not removed, and for an edge both in one such triangle
        bool stays(Ghost g, HashSet<int> removedSet)
        {
            int u = g.at.a, v = (g.at.b != u) ? g.at.b : g.at.c;
            if (v == u)
                return vertex_stays(u, removedSet);
            foreach (Index3i tv in added)
                if ((tv.a == u || tv.b == u || tv.c == u) && (tv.a == v || tv.b == v || tv.c == v))
                    return true;
            int eid = Mesh.FindEdge(u, v);
            if (eid < 0)
                return false;
            Index2i et = Mesh.GetEdgeT(eid);
            return removedSet.Contains(et.a) == false || (et.b != DMesh3.InvalidID && removedSet.Contains(et.b) == false);
        }

        bool vertex_stays(int u, HashSet<int> removedSet)
        {
            foreach (Index3i tv in added)
                if (tv.a == u || tv.b == u || tv.c == u)
                    return true;
            foreach (int t in Mesh.VtxTrianglesItr(u))
                if (removedSet.Contains(t) == false)
                    return true;
            return false;
        }

        // The added triangles' pairs among themselves (#1630, O3c): an edit that contracts a vertex onto a hub adds the hub's
        // whole star, and every pair of it was tested (O(k^2) exact tests in one evaluation). Where at least
        // MeshRepairMetrics.HubDegree non-degenerate added triangles share a vertex h, the pairs among them are the candidates of
        // the star test (MeshStarIntersections.Candidates, #2230: no false negative; their proposed positions, which share
        // one position of h); a pair that is not a candidate shares exactly the id h (a second shared vertex puts its direction
        // into both ranges) and does not meet beyond it, which is the answer of the pair test. Candidates may answer "all
        // pairs" (null): then every pair is tested. The other pairs are tested as before. The order of the tests changes, not
        // the count of intersections: the decision is the same. The tests made are charged (count_added_test, #2380 (b2)),
        // so the filter lowers the effort
        bool[] addedStar;
        int[] addedCandStart, addedCandList;
        int addedHub = -1;
        // for tests: the pairs of added triangles that the star test took from the pair test in the last Apply
        internal long StarSkippedAddedPairs;
        // for tests: the added triangles' pairs are all tested on this thread (the reference of the filter)
        [ThreadStatic] internal static bool NoAddedStarOnThisThread;
        bool useAddedStar = true;

        // the intersecting pairs of the added triangle i with the added triangles after it, counted into newI (and recorded for the
        // partner lists); false as soon as newI passes limit. A pair of two triangles of the star of addedHub is tested only if
        // it is a candidate of the star test (added_star_pairs); every other pair is tested
        bool added_pairs(int i, Triangle3d[] tris, bool[] degen, ref int newI, int limit)
        {
            Index3i t = added[i];
            bool starI = addedStar != null && addedStar[i];
            for (int j = i + 1; j < added.Count; ++j)
                if (degen[j] == false && (starI == false || addedStar[j] == false) && count_added_test() && intersects(t, ref tris[i], added[j], ref tris[j])) {
                    if (++newI > limit) { keep_blockers(i, ~j); return false; }
                    if (recording) recordPairs.Add(new Index2i(i, ~j));
                }
            if (starI)
                for (int k = addedCandStart[i]; k < addedCandStart[i + 1]; ++k) {
                    int j = addedCandList[k];
                    if (count_added_test() && intersects(t, ref tris[i], added[j], ref tris[j])) {
                        if (++newI > limit) { keep_blockers(i, ~j); return false; }
                        if (recording) recordPairs.Add(new Index2i(i, ~j));
                    }
                }
            return true;
        }

        // for tests: the intersecting pairs among the triangles tris (corners T), as the new loop of improves counts them (the
        // star filter of added_star_pairs included), and the same by testing every pair; ok is false where the count passed
        // limit (the early exit of improves, which then stops counting)
        internal int AddedPairIntersectionsForTests(List<Index3i> tris, Triangle3d[] T, out int everyPair, out bool ok, int limit = int.MaxValue)
        {
            begin_edit();
            added.AddRange(tris);
            var degen = new bool[T.Length];
            for (int i = 0; i < T.Length; ++i)
                degen[i] = ExactTriangleIntersection.IsDegenerate(ref T[i]);
            added_star_pairs(T, degen);
            int n = 0;
            ok = true;
            for (int i = 0; i < T.Length && ok; ++i)
                if (degen[i] == false)
                    ok = added_pairs(i, T, degen, ref n, limit);
            everyPair = 0;
            for (int i = 0; i < T.Length; ++i)
                for (int j = i + 1; j < T.Length; ++j)
                    if (degen[i] == false && degen[j] == false && intersects(tris[i], ref T[i], tris[j], ref T[j]))
                        everyPair++;
            recordPairs.Clear();
            addedStar = null;
            begin_edit();
            return n;
        }

        // (counts one exact test of two added triangles; true)
        bool count_added_test()
        {
            ExactPairTests++; ExactPairTestsAdded++;
            log_test(int.MinValue);
            return true;
        }

        void added_star_pairs(Triangle3d[] tris, bool[] degen)
        {
            addedStar = null;
            addedHub = -1;
            int k = added.Count;
            if (useAddedStar == false || k < gs.MeshRepairMetrics.HubDegree)
                return;
            // the vertex shared by the most non-degenerate added triangles (the smaller id on a tie)
            var count = new Dictionary<int, int>();
            int best = -1, bestCount = 0;
            for (int i = 0; i < k; ++i) {
                if (degen[i])
                    continue;
                Index3i t = added[i];
                for (int c = 0; c < 3; ++c) {
                    int v = t[c], n;
                    count.TryGetValue(v, out n);
                    count[v] = ++n;
                    if (n > bestCount || (n == bestCount && v < best)) { bestCount = n; best = v; }
                }
            }
            if (bestCount < gs.MeshRepairMetrics.HubDegree)
                return;
            // the star's triangles in the order of added, their link vertices at their proposed positions, and the hub's
            var local = new int[bestCount];
            var a = new Vector3d[bestCount];
            var b = new Vector3d[bestCount];
            Vector3d hp = Vector3d.Zero;
            int m = 0;
            for (int i = 0; i < k; ++i) {
                if (degen[i])
                    continue;
                Index3i t = added[i];
                int c = t.a == best ? 0 : t.b == best ? 1 : t.c == best ? 2 : -1;
                if (c < 0)
                    continue;
                Vector3d p0 = tris[i].V0, p1 = tris[i].V1, p2 = tris[i].V2;
                if (c == 0) { hp = p0; a[m] = p1; b[m] = p2; }
                else if (c == 1) { hp = p1; a[m] = p2; b[m] = p0; }
                else { hp = p2; a[m] = p0; b[m] = p1; }
                local[m++] = i;
            }
            long[] keys = gs.MeshStarIntersections.Candidates(hp, a, b, m);
            if (keys == null)
                return;
            // the candidates per added triangle (j > i: local order is added order), as lists
            addedStar = new bool[k];
            for (int q = 0; q < m; ++q)
                addedStar[local[q]] = true;
            addedCandStart = new int[k + 1];
            foreach (long key in keys)
                addedCandStart[local[(int)(key >> 32)] + 1]++;
            for (int i = 0; i < k; ++i)
                addedCandStart[i + 1] += addedCandStart[i];
            addedCandList = new int[keys.Length];
            var fill = (int[])addedCandStart.Clone();
            foreach (long key in keys)
                addedCandList[fill[local[(int)(key >> 32)]]++] = local[(int)(key & 0xffffffffL)];
            addedHub = best;
            long all = (long)m * (m - 1) / 2;
            StarSkippedAddedPairs += all - keys.Length;
        }

        // (CheckOnThisThread) every pair of the star that is not a candidate does not intersect
        void check_added_star_pairs(Triangle3d[] tris, bool[] degen)
        {
            var candidate = new HashSet<long>(g3.EdgeKeyComparer.Instance);
            for (int i = 0; i < added.Count; ++i)
                if (addedStar[i])
                    for (int q = addedCandStart[i]; q < addedCandStart[i + 1]; ++q)
                        candidate.Add(((long)i << 32) | (uint)addedCandList[q]);
            for (int i = 0; i < added.Count; ++i)
                for (int j = i + 1; j < added.Count; ++j)
                    if (addedStar[i] && addedStar[j] && candidate.Contains(((long)i << 32) | (uint)j) == false
                        && intersects(added[i], ref tris[i], added[j], ref tris[j]))
                        throw new InvalidOperationException("MeshRoundingRepair: the star test took an intersecting pair of added triangles");
        }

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
        // for tests: the new side tests every box neighbour on this thread (the reference of the filter)
        [ThreadStatic] internal static bool NoStarFilterOnThisThread;
        bool useStarFilter = true;
        // for tests: the pairs the star filter took from the pair test in the last Apply
        internal long StarSkippedPairs;
        // for tests and the budget measurement (#2378, #2380): the exact pair tests the evaluations made in the last Apply, in all
        // and those of the old loop and of the added triangles among themselves; the tests of CheckOnThisThread are not counted
        // (they are counted against the budget, pairTests)
        internal long ExactPairTests, ExactPairTestsOld, ExactPairTestsAdded;

        // (diagnostics, #1047 / the lever comparison of docs/internal/research/ROUNDING_BUDGET_LEVERS_2026-12.md, 4a; no behaviour change) the
        // evaluations that improves rejects on the count, when the added triangles' intersections pass the removed ones' (newI > oldI):
        // how many, the exact tests of their new side (the added triangles against their box neighbours and each other), and the fewest
        // tests that can reach that exit (oldI + 1, every test a hit). CountRejectionRatios counts them by tests made over that fewest:
        // below 2, 4, 8, 16, 64 and from 64 on. Reset per Apply()
        internal long CountRejections, CountRejectionTests, CountRejectionFewestTests;
        internal readonly long[] CountRejectionRatios = new long[6];
        long newSideStart;

        // The tie exit with the old partners first (H1 + 4a of docs/internal/research/ROUNDING_BUDGET_LEVERS_2026-12.md; owner 2026-12-08; #1047,
        // 42327). improves accepts an edit only if it removes a defect: where it removes no degenerate triangle (newB == oldB), removes no
        // contact and is not a neutral contraction, only newI < oldI is accepted, so a tie (newI == oldI) is rejected like newI > oldI and
        // the new side's count can stop at oldI - 1 instead of oldI (the tie exit). Before the added triangles are tested against their box
        // neighbours, they are tested against the old intersecting partners of the removed triangles (the partner lists): an edit moves a
        // few vertices by at most the bound, so these are its likely intersections, and an edit that keeps them reaches the exit after
        // about oldI tests instead of after the neighbours tested before them. The pass tests only pairs the loop after it would test (the
        // same box overlap as near, the same star filter, no degenerate triangle; check mode asserts the first), in ascending id, and the
        // loop skips the pairs it tested. The decision of every evaluation is the same (it depends on the final counts only, not on the
        // order or the point of the exit), and an accepted edit makes the same tests once each and records the same pairs: the result and
        // the evaluations are the same unless the run stops on the pair-test budget. The budget counts fewer tests, so a run that stops
        // makes more evaluations and stops later (the class of O3c, #2394). That it stops no earlier and leaves no more defects is
        // measured, not proved: the pass can test a pair the old order would not have reached before its exit
        // (docs/internal/design/SAFE_ROUNDING.md, "The tie exit with the old partners first")
        [ThreadStatic] internal static bool NoOldPartnersFirstOnThisThread;
        [ThreadStatic] internal static bool NoTieExitOnThisThread;
        // for tests: the evaluations that may accept a tie with oldI > 0 and newB == oldB, [0] neutral contractions, [1] edits that remove a
        // contact (counted where the array is set; the inputs that reach them are few)
        [ThreadStatic] internal static long[] TieKindsOnThisThread;
        bool useOldPartnersFirst = true, useTieExit = true;
        // (diagnostics) the pass's exact tests, its intersecting pairs, the evaluations it rejected, and the evaluations rejected at the
        // tie exit (newI reached oldI where a tie cannot be accepted)
        internal long WitnessTests, WitnessHits, WitnessExits, TieExits;
        readonly List<int> witnesses = new List<int>();
        readonly HashSet<int> witnessSet = new HashSet<int>();
        readonly List<int> witnessNear = new List<int>();
        readonly HashSet<int> witnessNearSet = new HashSet<int>();
        readonly HashSet<long> witnessTested = new HashSet<long>(g3.EdgeKeyComparer.Instance);

        static long witness_key(int i, int x) => ((long)i << 32) | (uint)x;

        // whether improves rejects a tie (newI == oldI) of an edit: only with as many degenerate triangles as before (newB == oldB; one
        // fewer is better, see the end of improves_core), when it removes no contact and is not a neutral contraction (those accept
        // newI + newB <= oldI + oldB)
        internal static bool TieCannotBeAccepted(int newB, int oldB, bool removesContact, bool neutral)
        {
            return newB == oldB && removesContact == false && neutral == false;
        }

        // the decision of improves on the counts (newB > oldB was rejected before): fewer is better; an edit that removes a contact, or a
        // neutral contraction, may keep the counts
        internal static bool Accepts(int newI, int newB, int oldI, int oldB, bool removesContact, bool neutral)
        {
            return newI + newB < oldI + oldB || ((removesContact || neutral) && newI + newB <= oldI + oldB);
        }

        // the pass: false as soon as newI passes limit (oldI, or oldI - 1 at the tie exit; the caller exits on the count)
        bool witness_pass(Triangle3d[] tris, bool[] degen, HashSet<int> removedSet, ref int newI, int limit)
        {
            witnesses.Clear();
            witnessSet.Clear();
            foreach (int r in removed) {
                List<int> list;
                if (partners.TryGetValue(r, out list))
                    foreach (int x in list)
                        if (removedSet.Contains(x) == false && Mesh.IsTriangle(x) && witnessSet.Add(x))
                            witnesses.Add(x);
            }
            if (witnesses.Count == 0)
                return true;
            witnesses.Sort();
            for (int i = 0; i < added.Count; ++i) {
                if (degen[i])
                    continue;
                Index3i t = added[i];
                AxisAlignedBox3d bt = box(t);
                tHub = -1;
                bool witnessNearOf = false;
                foreach (int x in witnesses) {
                    Index3i u = Mesh.GetTriangle(x);
                    // (the pairs the loop after the pass tests: x is a box neighbour of t (near: the closed boxes overlap), the star
                    // filter does not take it, and it is not degenerate)
                    if (closed_overlap(box(u), bt) == false)
                        continue;
                    if (useStarFilter && star_apart(t, ref tris[i], x, u))
                        continue;
                    Triangle3d U = triangle(u);
                    if (ExactTriangleIntersection.IsDegenerate(ref U))
                        continue;
                    if (far_apart(i, t, ref tris[i], u, ref U))
                        continue;
                    if (check) {
                        // (the box of the added triangle taken anew, not the pass's own; once per added triangle, not per pair: near
                        // with check_near scans every triangle, which per pair made the checked runs of a fan 18 s, #2488)
                        if (witnessNearOf == false) {
                            witnessNear.Clear();
                            near(box(added[i]), witnessNear);
                            witnessNearSet.Clear();
                            witnessNearSet.UnionWith(witnessNear);
                            witnessNearOf = true;
                        }
                        if (witnessNearSet.Contains(x) == false)
                            throw new InvalidOperationException($"MeshRoundingRepair: the old partner {x} of the pass is no box neighbour of the added triangle {i}");
                    }
                    ExactPairTests++;
                    log_test(x);
                    WitnessTests++;
                    witnessTested.Add(witness_key(i, x));
                    if (intersects(t, ref tris[i], u, ref U)) {
                        WitnessHits++;
                        if (++newI > limit) {
                            WitnessExits++;
                            return false;
                        }
                        if (recording) recordPairs.Add(new Index2i(i, x));
                    }
                }
            }
            return true;
        }

        // The last blockers first (#3384). The searches propose hundreds of moves of the same one or two vertices, and mostly the same pairs of
        // triangles refuse them: an added triangle (its index in the edit) with a triangle of the mesh, or with another added one (~index).
        // The last such pairs are kept, the newest first, and tested before everything else: an edit that has enough intersections among them
        // is refused at once. The decision is that of the full count, which would find these intersections too. Nothing has to be forgotten
        // after an edit: a kept pair is only a guess what to test first.
        // Effort: a refusal here counts the fewest tests that the full count could refuse with (a hit each), and an evaluation that is not refused
        // here counts nothing for them (they are at most BlockersKept per evaluation, and the evaluations are bounded themselves). So no
        // evaluation counts more than without them: a run that stops on the pair-test budget stops no earlier, any other makes the same edits
        // They are tested only in a series of refusals, after BlockersAfter evaluations in a row that were refused on the count: where the edits
        // are mostly accepted the tests would be for nothing
        const int BlockersKept = 16, BlockersAfter = 2;
        int refusedInARow;
        // (CheckOnThisThread: the full count after a refusal by kept pairs, which must refuse too. It charges and keeps what the refusal alone
        // does, so that a checked run stops where the run stops: the intersections the refusal found, 0 outside, and the effort before it)
        int blockedEnough;
        long blockedPairTests, blockedAddedTests, blockedNeighbours, blockedScanUnits, blockedWitnessTests, blockedWitnessHits, blockedWitnessExits;
        readonly List<Index2i> blockers = new List<Index2i>(BlockersKept);
        bool useBlockers = true;
        // (the intersecting pairs of an evaluation are kept for the partner lists or for the blockers)
        bool recording { get { return usePartners || useBlockers; } }
        // for tests and measurements: Apply without them on this thread; the tests of kept pairs, and the edits they refused
        [ThreadStatic] internal static bool NoBlockersOnThisThread;
        internal long BlockerTests, BlockerHits;

        // after a refusal on the count: the pairs that made it, the last one in front
        void keep_blockers(int i, int x)
        {
            if (blockedEnough > 0)
                return;
            for (int k = Math.Max(0, recordPairs.Count - BlockersKept + 1); k < recordPairs.Count; ++k)
                keep_blocker(recordPairs[k]);
            keep_blocker(new Index2i(i, x));
        }

        void keep_blocker(Index2i pair)
        {
            blockers.Remove(pair);
            if (blockers.Count == BlockersKept)
                blockers.RemoveAt(BlockersKept - 1);
            blockers.Insert(0, pair);
        }

        // are enough of the kept pairs intersections of the proposed edit
        bool blocked_again(Triangle3d[] tris, bool[] degen, HashSet<int> removedSet, int enough)
        {
            int hits = 0;
            for (int k = 0; k < blockers.Count && hits + blockers.Count - k >= enough; ++k) {
                Index2i pair = blockers[k];
                int i = pair.a, x = pair.b;
                if (i >= tris.Length || degen[i])
                    continue;
                Index3i u;
                Triangle3d U;
                if (x < 0) {
                    if (~x >= tris.Length || degen[~x])
                        continue;
                    u = added[~x];
                    U = tris[~x];
                } else {
                    if (Mesh.IsTriangle(x) == false || removedSet.Contains(x))
                        continue;
                    u = Mesh.GetTriangle(x);
                    U = triangle(u);
                    if (ExactTriangleIntersection.IsDegenerate(ref U))
                        continue;
                }
                BlockerTests++;
                if (intersects(added[i], ref tris[i], u, ref U) && ++hits == enough) {
                    BlockerHits++;
                    keep_blocker(pair);
                    return true;
                }
            }
            return false;
        }

        // the exit of improves on the count (newI > oldI, or newI == oldI at the tie exit): its counters, then false
        bool count_exit(int oldI, int newI, bool tieExit)
        {
            refusedInARow++;
            if (blockedEnough > 0) {
                newSideStart = blockedPairTests;
                ExactPairTests = blockedPairTests + blockedEnough;
                ExactPairTestsAdded = blockedAddedTests;
                enumeratedNeighbours = blockedNeighbours;
                scanUnits = blockedScanUnits;
                WitnessTests = blockedWitnessTests; WitnessHits = blockedWitnessHits; WitnessExits = blockedWitnessExits;
                newI = blockedEnough;
                blockedEnough = 0;
            }
            if (tieExit && newI == oldI)
                TieExits++;
            // (diagnostics: at the tie exit the edit adds no intersection, past it one more than it removes)
            rejectedBy = newI > oldI ? RejectNewDefect : RejectNoGain;
            long made = ExactPairTests - newSideStart;
            CountRejections++;
            CountRejectionTests += made;
            CountRejectionFewestTests += oldI + 1;
            double ratio = made / (double)(oldI + 1);
            int bin = ratio < 2 ? 0 : ratio < 4 ? 1 : ratio < 8 ? 2 : ratio < 16 ? 3 : ratio < 64 ? 4 : 5;
            CountRejectionRatios[bin]++;
            return false;
        }

        void drop_range(int tid)
        {
            if (tid >= 0 && tid < rangeHub.Length)
                rangeHub[tid] = -1;
        }

        KeyValuePair<Vector3d, Vector3d> hub_basis(int h)
        {
            KeyValuePair<Vector3d, Vector3d> b;
            if (hubBasis.TryGetValue(h, out b))
                return b;
            Vector3d hp = Mesh.GetVertex(h), n = Vector3d.Zero;
            foreach (int tid in Mesh.VtxTrianglesItr(h)) {
                Index3i tv = Mesh.GetTriangle(tid);
                Vector3d a = Mesh.GetVertex(tv.a) - hp, c = Mesh.GetVertex(tv.b) - hp, d = Mesh.GetVertex(tv.c) - hp;
                n += (c - a).Cross(d - a);
            }
            Vector3d e1, e2;
            gs.MeshStarIntersections.Basis(n, out e1, out e2);
            b = new KeyValuePair<Vector3d, Vector3d>(e1, e2);
            hubBasis[h] = b;
            return b;
        }

        // the two corners of t other than h, as differences to hp (positions from T, in the order of t's corners)
        static void link_of(Index3i t, ref Triangle3d T, int h, Vector3d hp, out Vector3d qa, out Vector3d qb)
        {
            if (t.a == h) { qa = T.V1 - hp; qb = T.V2 - hp; }
            else if (t.b == h) { qa = T.V2 - hp; qb = T.V0 - hp; }
            else { qa = T.V0 - hp; qb = T.V1 - hp; }
        }

        // the range of the added triangle being tested, for its hub tHub (-1: none computed yet; reset per added triangle)
        int tHub = -1;
        bool tOk;
        double tLo, tHi;

        // t (added, with its proposed corners T) and the current triangle x = u share exactly one vertex id, a hub, and their
        // azimuth ranges around it do not overlap: they do not meet beyond it
        bool star_apart(Index3i t, ref Triangle3d T, int x, Index3i u)
        {
            int h = -1, shared = 0;
            for (int k = 0; k < 3; ++k)
                if (u[k] == t.a || u[k] == t.b || u[k] == t.c) { h = u[k]; shared++; }
            // (a hub that the edit moves is not one point for t and u; one that is "moved" to its own position, as the kept vertex
            // of a contraction onto it, is)
            if (shared != 1)
                return false;
            if (h != tHub && ((h == movedV && movedPos != Mesh.GetVertex(h)) || (h == movedV2 && movedPos2 != Mesh.GetVertex(h))
                || Mesh.GetVtxEdgeCount(h) < gs.MeshRepairMetrics.HubDegree))
                return false;
            // (t's range first: it is computed once per added triangle and hub; a wide t is tested with every neighbour)
            if (tHub != h) {
                tOk = added_range(t, ref T, h, out tLo, out tHi);
                tHub = h;
            }
            if (tOk == false)
                return false;
            // the current wedge's range, cached
            if (current_range(x, u, h) == false)
                return false;
            return gs.MeshStarIntersections.IntervalsOverlap(tLo, tHi, rangeLo[x], rangeHi[x]) == false;
        }

        // ---- #2478 lever 2 (O3b step 2): the hub queries of the small evaluations by a persistent index ----
        //
        // An added triangle t with a corner at a hub h of this Apply queried near, which returns the whole star of h (every
        // triangle at h has h's position in its box, as t has): deg(h) neighbours per query, of which the star filter takes
        // all but a few, in every evaluation that adds a triangle at h (a collapse at the rim of a fan cap adds two). Here the
        // query lists, from structures that persist through the Apply (built at its first hub query):
        // - the rest index: the current triangles with no corner at a hub of this Apply, in a box tree built once, a tree of the
        //   changed ones and the few changed since (as near's structures; built anew when the changed pass max(1024, n / 16));
        // - the stars of the other hubs whose box (the union of their triangles' boxes, grown with every change) overlaps t's:
        //   their triangles with a box overlapping t's, all of them (the star filter takes none: it decides only pairs at h);
        // - the star of h: the triangles at h whose azimuth range comes within t's (the ranges of O3a, sorted by their start at
        //   the first query at h, when h's axis is fixed as by the star filter, a window as in batch_neighbours), the wide ones,
        //   those changed since the sort (placed by their current range; sorted anew when they pass max(64, deg / 16)) and those
        //   sharing a second corner with t, each with a box that overlaps t's (closed, as near).
        // What it leaves out of near's answer is exactly what star_apart takes; the tests are made in ascending id (the hub
        // queries are ordered, #2407), so the same tests in the same order: the same mesh. The effort counts the neighbours the
        // loop keeps (not removed, not taken by the star filter), as for the batch and for near; a query of near counts those the
        // filter takes too, as near lists them all and the count must bound that work. near's structures are synced as the query
        // would have left them (sync_near), so every other query keeps its order. The effort of the neighbours never exceeds the
        // one of the code before; the scan charge (#2478 lever B, ScanUnits) adds the hub's star size to it, and a run that reached
        // neither the budget nor, in the joint stage, 15/16 of it makes the same edits and tests. A
        // query the index cannot answer (t at two hubs, h moved by the edit or with fewer than HubDegree edges, t wide around h)
        // queries near as before
        [ThreadStatic] internal static bool NoHubIndexOnThisThread;
        bool useHubIndex = true;
        // for tests: the effort of the code before lever 2 (no hub index; every box neighbour counted, the old side's too), the
        // reference of the identity; and the logs of the exact tests ((evaluation, partner): the triangle id, or int.MinValue for
        // a pair of added triangles) and of the effort counted at the start of each evaluation
        [ThreadStatic] internal static bool LegacyEffortOnThisThread;
        bool legacyEffort;
        [ThreadStatic] internal static List<long> TestLogOnThisThread;
        [ThreadStatic] internal static List<long> EffortLogOnThisThread;
        // for tests: the builds of near's dirty tree ((evaluation, triangles in it)): the moments sync_near keeps
        [ThreadStatic] internal static List<long> DirtyTreeLogOnThisThread;
        List<long> testLog, effortLog, dirtyTreeLog;

        void log_test(int partner)
        {
            testLog?.Add(((long)evaluations << 32) | (uint)partner);
        }
        // for tests: the hub queries the index answered, those it left to near, the sorts of a star and the builds of the rest index
        internal long HubIndexQueries, HubIndexFallbacks, HubIndexSorts, HubIndexRestBuilds;
        // for tests: the triangles of a star the index visited (listed or not): the work of the star's listing, not charged
        internal long StarVisits;
        // for tests (CheckOnThisThread): the box neighbours of the new side's queries answered by the index or the batch, not
        // removed, that the star filter takes, listed or not: the effort with the filter is the one without it less these
        internal long StarTakenNeighbours;
        // for tests: the queries left to near, by reason (HubIndexReason)
        internal readonly long[] HubIndexFallbackReasons = new long[8];
        internal enum HubIndexReason { Answered, TwoHubs, MovedHub, FewEdges, Wide, TooManyHubs, OtherStar, NoStar }
        HubIndexReason lastHubIndexReason;
        int lastIndexHub;
        bool hubIndexBuilt;

        // the triangles of a star whose azimuth range is at most W wide, sorted by the start of the range (Lo, Ids: from the sort; CLo,
        // CId: those changed since, placed by their current range): a window [lo - W, hi] over the starts holds every one whose
        // range can overlap [lo, hi]
        sealed class WidthClass
        {
            public double W;
            public double[] Lo = new double[0];
            public int[] Ids = new int[0];
            public int Count;
            public readonly List<double> CLo = new List<double>();
            public readonly List<int> CId = new List<int>();
        }

        sealed class StarIndex
        {
            public int Hub;
            // class k holds the ranges with width in (W0 * 2^(k-1), W0 * 2^k] (class 0: up to W0 = the narrowest width): the wedges of
            // a class are within a factor of two in width, so few of them lie within their width of a range, whatever the distribution
            // of the widths (#2478: a star with a tight cluster of wedges and a long tail of wider ones, the cluster above or below
            // the median)
            public readonly List<WidthClass> Classes = new List<WidthClass>();
            public double Width;
            // the wide ones (rangeOk false, or wider than the last class): listed with every query
            public readonly List<int> Wide = new List<int>();
            // the triangles changed since the sort: Raw (to be placed), then by their current range in its class or in CWide;
            // COf: where each placed one is (Cls -1: in CWide)
            public readonly HashSet<int> ChangedSet = new HashSet<int>();
            public readonly List<int> Raw = new List<int>();
            public readonly HashSet<int> CWide = new HashSet<int>();
            public readonly Dictionary<int, Place> COf = new Dictionary<int, Place>();
            public AxisAlignedBox3d Box;
            public int Degree;
            // sorted (at the first query at the hub, when its axis is fixed, as the star filter fixes it); grown: Box grew since the
            // tree of the stars' boxes was built
            public bool Sorted, Grown;
        }

        struct Place
        {
            public int Cls;
            public double Lo;
        }

        // the class of a range of width w in si (created as needed), or -1: wide (not finite, or beyond the last class)
        static int width_class(StarIndex si, double w)
        {
            if (double.IsNaN(w) || double.IsInfinity(w))
                return -1;
            double wk = si.Width;
            int k = 0;
            if (!(w <= wk)) {
                if (!(wk > 0))
                    return -1;
                while (!(w <= wk)) {
                    wk *= 2;
                    if (++k > 62)
                        return -1;
                }
            }
            while (si.Classes.Count <= k)
                si.Classes.Add(new WidthClass { W = si.Classes.Count == 0 ? si.Width : si.Classes[si.Classes.Count - 1].W * 2 });
            return k;
        }

        // (as near's structures: a tree built once, a tree of the triangles changed since, and the few changed since that, scanned)
        sealed class RestIndex
        {
            public TriangleBoxTree Tree;
            public List<int> Tids;
            public readonly HashSet<int> Changed = new HashSet<int>();
            public TriangleBoxTree ChangedTree;
            public List<int> ChangedTids;
            public readonly List<int> Pending = new List<int>();
            public readonly HashSet<int> PendingSet = new HashSet<int>();
        }

        RestIndex restIndex;
        readonly Dictionary<int, StarIndex> starIndex = new Dictionary<int, StarIndex>();
        // the boxes of the stars in a tree (hubTreeIds: the hub of each), and the stars whose box grew since (scanned)
        TriangleBoxTree hubTree;
        readonly List<int> hubTreeIds = new List<int>();
        readonly List<StarIndex> grownStars = new List<StarIndex>();
        readonly List<int> hubHits = new List<int>();
        readonly List<int> indexHits = new List<int>();
        int[] indexStamp = new int[0];
        int indexStampGen;

        // the box of t at the current positions (not the proposed ones)
        AxisAlignedBox3d box_now(Index3i t)
        {
            var b = new AxisAlignedBox3d(Mesh.GetVertex(t.a));
            b.Contain(Mesh.GetVertex(t.b)); b.Contain(Mesh.GetVertex(t.c));
            return b;
        }

        // triangle tid changed (or is removed next): into the changed sets of the indexes
        void index_changed(int tid)
        {
            if (hubIndexBuilt == false)
                return;
            restIndex.Changed.Add(tid);
            if (restIndex.ChangedTree != null && restIndex.PendingSet.Add(tid))
                restIndex.Pending.Add(tid);
            if (Mesh.IsTriangle(tid) == false)
                return;
            Index3i t = Mesh.GetTriangle(tid);
            for (int c = 0; c < 3; ++c) {
                StarIndex si;
                if (starIndex.TryGetValue(t[c], out si)) {
                    if (si.Sorted) {
                        si.ChangedSet.Add(tid);
                        si.Raw.Add(tid);
                    }
                    si.Box.Contain(box_now(t));
                    if (si.Grown == false) {
                        si.Grown = true;
                        grownStars.Add(si);
                    }
                }
            }
        }

        // the indexes, at the first hub query of the Apply: the rest, and the box of every hub's star (a star is sorted by azimuth
        // at its first query only: the sort reads the hub's axis, which is fixed at its first use, as by the star filter)
        void build_hub_index()
        {
            if (hubIndexBuilt)
                return;
            for (int v = 0; v < hubAtStart.Length; ++v) {
                if (hubAtStart[v] == false || Mesh.IsVertex(v) == false)
                    continue;
                var si = new StarIndex { Hub = v, Box = AxisAlignedBox3d.Empty };
                foreach (int x in Mesh.VtxTrianglesItr(v))
                    si.Box.Contain(box_now(Mesh.GetTriangle(x)));
                starIndex[v] = si;
            }
            build_hub_tree();
            restIndex = new RestIndex();
            build_rest(restIndex);
            hubIndexBuilt = true;
        }

        void build_hub_tree()
        {
            hubTreeIds.Clear();
            var boxes = new List<AxisAlignedBox3d>();
            foreach (KeyValuePair<int, StarIndex> e in starIndex) {
                hubTreeIds.Add(e.Key);
                boxes.Add(e.Value.Box);
                e.Value.Grown = false;
            }
            hubTree = new TriangleBoxTree(boxes);
            grownStars.Clear();
        }

        void build_rest(RestIndex r)
        {
            r.Tids = new List<int>();
            var boxes = new List<AxisAlignedBox3d>();
            foreach (int tid in Mesh.TriangleIndices()) {
                Index3i t = Mesh.GetTriangle(tid);
                if (has_hub_corner(t))
                    continue;
                r.Tids.Add(tid);
                boxes.Add(box_now(t));
            }
            r.Tree = new TriangleBoxTree(boxes);
            r.Changed.Clear();
            r.ChangedTree = null;
            r.Pending.Clear();
            r.PendingSet.Clear();
            HubIndexRestBuilds++;
        }

        // the star of si.Hub in width classes (W0 = the narrowest width, so that no class holds a cluster of wedges much narrower than its
        // bound; wider by factors of two, at most 62 of them), each sorted by the start of
        // the ranges; those with no range (wide) or wider than the last class apart
        void sort_star(StarIndex si)
        {
            int h = si.Hub;
            var ids = new List<int>();
            if (Mesh.IsVertex(h))
                foreach (int x in Mesh.VtxTrianglesItr(h))
                    ids.Add(x);
            ids.Sort();
            si.Degree = ids.Count;
            si.Box = AxisAlignedBox3d.Empty;
            var widths = new List<double>();
            foreach (int x in ids) {
                Index3i u = Mesh.GetTriangle(x);
                si.Box.Contain(box_now(u));
                if (current_range(x, u, h))
                    widths.Add(rangeHi[x] - rangeLo[x]);
            }
            widths.Sort();
            si.Width = widths.Count > 0 ? widths[0] : 0;
            si.Classes.Clear();
            si.Wide.Clear();
            var cls = new int[ids.Count];
            for (int n = 0; n < ids.Count; ++n) {
                int x = ids[n];
                cls[n] = rangeOk[x] == false ? -1 : width_class(si, rangeHi[x] - rangeLo[x]);
                if (cls[n] >= 0)
                    ++si.Classes[cls[n]].Count;
                else
                    si.Wide.Add(x);
            }
            foreach (WidthClass c in si.Classes) {
                c.Lo = new double[c.Count];
                c.Ids = new int[c.Count];
                c.Count = 0;
            }
            for (int n = 0; n < ids.Count; ++n)
                if (cls[n] >= 0) {
                    WidthClass c = si.Classes[cls[n]];
                    c.Lo[c.Count] = rangeLo[ids[n]];
                    c.Ids[c.Count++] = ids[n];
                }
            foreach (WidthClass c in si.Classes)
                Array.Sort(c.Lo, c.Ids, 0, c.Count);
            si.ChangedSet.Clear();
            si.Raw.Clear();
            si.CWide.Clear(); si.COf.Clear();
            si.Sorted = true;
            HubIndexSorts++;
        }

        // the neighbours of the added triangle t (corners T) at its hub h into list, or false (the caller queries near)
        bool hub_index_neighbours(Index3i t, ref Triangle3d T, List<int> list)
        {
            if (useHubIndex == false || useStarFilter == false || useCanonicalOrder == false || hubAtStart == null)
                return false;
            int h = -1;
            for (int c = 0; c < 3; ++c)
                if (t[c] < hubAtStart.Length && hubAtStart[t[c]]) {
                    if (h >= 0)
                        return fallback(HubIndexReason.TwoHubs);
                    h = t[c];
                }
            if (h < 0)
                return false;
            if ((h == movedV && movedPos != Mesh.GetVertex(h)) || (h == movedV2 && movedPos2 != Mesh.GetVertex(h)))
                return fallback(HubIndexReason.MovedHub);
            if (Mesh.GetVtxEdgeCount(h) < gs.MeshRepairMetrics.HubDegree)
                return fallback(HubIndexReason.FewEdges);
            double lo, hi;
            if (added_range(t, ref T, h, out lo, out hi) == false)
                return fallback(HubIndexReason.Wide);
            build_hub_index();
            AxisAlignedBox3d q = box(t);
            StarIndex si;
            if (starIndex.TryGetValue(h, out si) == false)
                return fallback(HubIndexReason.NoStar);
            lastHubIndexReason = HubIndexReason.Answered;
            lastIndexHub = h;
            // (near's structures as the query of near would leave them)
            sync_near();
            HubIndexQueries++;
            list.Clear();
            if (indexStamp.Length < Mesh.MaxTriangleID)
                indexStamp = new int[Math.Max(Mesh.MaxTriangleID, 2 * indexStamp.Length)];
            if (++indexStampGen == int.MaxValue) {
                Array.Clear(indexStamp, 0, indexStamp.Length);
                indexStampGen = 1;
            }
            // the rest
            RestIndex r = restIndex;
            if (r.Changed.Count > Math.Max(1024, r.Tids.Count / 16))
                build_rest(r);
            indexHits.Clear();
            r.Tree.Query(q, indexHits);
            foreach (int k in indexHits) {
                int x = r.Tids[k];
                if (r.Changed.Contains(x) == false && Mesh.IsTriangle(x))
                    list.Add(x);
            }
            if (r.Changed.Count > 0) {
                if (r.ChangedTree == null || r.Pending.Count > 256) {
                    r.ChangedTids = new List<int>();
                    var boxes = new List<AxisAlignedBox3d>();
                    foreach (int x in r.Changed) {
                        if (Mesh.IsTriangle(x) == false)
                            continue;
                        r.ChangedTids.Add(x);
                        boxes.Add(box_now(Mesh.GetTriangle(x)));
                    }
                    r.ChangedTree = new TriangleBoxTree(boxes);
                    r.Pending.Clear();
                    r.PendingSet.Clear();
                }
                indexHits.Clear();
                r.ChangedTree.Query(q, indexHits);
                foreach (int k in indexHits) {
                    int x = r.ChangedTids[k];
                    if (r.PendingSet.Contains(x) == false && Mesh.IsTriangle(x) && has_hub_corner(Mesh.GetTriangle(x)) == false)
                        list.Add(x);
                }
                foreach (int x in r.Pending)
                    if (Mesh.IsTriangle(x)) {
                        Index3i u = Mesh.GetTriangle(x);
                        if (has_hub_corner(u) == false && closed_overlap(box_now(u), q))
                            list.Add(x);
                    }
            }
            // the stars of the other hubs whose box overlaps t's: their triangles with a box overlapping it (not at h: the star filter
            // takes none of them, they are counted, as near's would be)
            if (grownStars.Count > 64)
                build_hub_tree();
            hubHits.Clear();
            hubTree.Query(q, hubHits);
            foreach (int k in hubHits)
                other_star(starIndex[hubTreeIds[k]], h, q, list);
            foreach (StarIndex g in grownStars)
                other_star(g, h, q, list);
            // the star of h
            if (si.Sorted == false || si.ChangedSet.Count > Math.Max(64, si.Degree / 16))
                sort_star(si);
            foreach (int x in si.Wide)
                star_add(x, h, q, list);
            // (a slack far above the rounding of IntervalsOverlap's shifted ends; the decision is star_apart's)
            const double slack = 1e-9;
            // (the changed ones placed by their current range; then the wide ones and those within the window of t's range)
            place_changed(si);
            foreach (int x in si.CWide)
                star_add(x, h, q, list);
            // (per class, the starts within its width of t's range, at the three shifts)
            foreach (WidthClass c in si.Classes)
                for (int k = -1; k <= 1; ++k) {
                    double shift = k * 2 * Math.PI;
                    double from = lo - shift - c.W - slack, to = hi - shift + slack;
                    if (c.CLo.Count > 0) {
                        int a = lower_bound(c.CLo, from);
                        for (int j = a; j < c.CLo.Count && c.CLo[j] <= to; ++j)
                            star_add(c.CId[j], h, q, list);
                    }
                    if (c.Count > 0) {
                        int a = lower_bound(c.Lo, c.Count, from);
                        for (int j = a; j < c.Count && c.Lo[j] <= to; ++j)
                            star_add(c.Ids[j], h, q, list);
                    }
                }
            // (sharing a second corner with t: star_apart decides nothing for them)
            for (int c = 0; c < 3; ++c) {
                int w = t[c];
                if (w == h || Mesh.IsVertex(w) == false)
                    continue;
                foreach (int x in Mesh.VtxTrianglesItr(w))
                    star_add(x, h, q, list);
            }
            return true;
        }

        // the changed triangles of si not placed yet: out of their old place, into the new one by their current range (none if no
        // longer at the hub)
        void place_changed(StarIndex si)
        {
            int h = si.Hub;
            foreach (int x in si.Raw) {
                Place old;
                if (si.COf.TryGetValue(x, out old)) {
                    if (old.Cls < 0)
                        si.CWide.Remove(x);
                    else {
                        WidthClass oc = si.Classes[old.Cls];
                        int j = lower_bound(oc.CLo, old.Lo);
                        while (oc.CId[j] != x)
                            ++j;
                        oc.CLo.RemoveAt(j);
                        oc.CId.RemoveAt(j);
                    }
                    si.COf.Remove(x);
                }
                if (Mesh.IsTriangle(x) == false)
                    continue;
                Index3i u = Mesh.GetTriangle(x);
                if (u.a != h && u.b != h && u.c != h)
                    continue;
                int k = current_range(x, u, h) == false ? -1 : width_class(si, rangeHi[x] - rangeLo[x]);
                if (k < 0) {
                    si.CWide.Add(x);
                    si.COf[x] = new Place { Cls = -1 };
                } else {
                    WidthClass c = si.Classes[k];
                    double v = rangeLo[x];
                    int j = lower_bound(c.CLo, v);
                    while (j < c.CLo.Count && c.CLo[j] == v && c.CId[j] < x)
                        ++j;
                    c.CLo.Insert(j, v);
                    c.CId.Insert(j, x);
                    si.COf[x] = new Place { Cls = k, Lo = v };
                }
            }
            si.Raw.Clear();
        }

        static int lower_bound(List<double> a, double v)
        {
            int lo = 0, hi = a.Count;
            while (lo < hi) {
                int mid = (lo + hi) >> 1;
                if (a[mid] < v) lo = mid + 1; else hi = mid;
            }
            return lo;
        }

        // the triangles of the star of another hub than h with a box overlapping q, once per query
        void other_star(StarIndex o, int h, AxisAlignedBox3d q, List<int> list)
        {
            if (o.Hub == h || closed_overlap(o.Box, q) == false || Mesh.IsVertex(o.Hub) == false)
                return;
            foreach (int x in Mesh.VtxTrianglesItr(o.Hub)) {
                if (indexStamp[x] == indexStampGen)
                    continue;
                Index3i u = Mesh.GetTriangle(x);
                if (u.a == h || u.b == h || u.c == h)
                    continue;    // (in h's star: listed from there)
                indexStamp[x] = indexStampGen;
                if (closed_overlap(box_now(u), q))
                    list.Add(x);
            }
        }

        // for tests: triangle tid of the mesh changed after the Apply (as an edit would mark it)
        internal void MarkChangedForTests(int tid)
        {
            mark_dirty(tid);
        }

        bool fallback(HubIndexReason why)
        {
            HubIndexFallbacks++;
            HubIndexFallbackReasons[(int)why]++;
            lastHubIndexReason = why;
            return false;
        }

        // for tests: the query of the added triangle t (corners T) against the current mesh, with the vertex moved (or -1) at
        // movedTo: whether the index answers it, and with what (list) or why not; the hubs of the last Apply
        internal HubIndexReason HubIndexQueryForTests(Index3i t, Triangle3d T, List<int> list, int moved = -1, Vector3d movedTo = default(Vector3d),
            int moved2 = -1, Vector3d movedTo2 = default(Vector3d))
        {
            if (dirty == null || tree == null)
                rebuild_tree();
            int saveV = movedV, saveV2 = movedV2;
            Vector3d savePos = movedPos, savePos2 = movedPos2;
            movedV = moved; movedPos = movedTo; movedV2 = moved2; movedPos2 = movedTo2;
            try {
                lastHubIndexReason = HubIndexReason.NoStar;
                if (hub_index_neighbours(t, ref T, list) == false && lastHubIndexReason == HubIndexReason.Answered)
                    lastHubIndexReason = HubIndexReason.NoStar;
                return lastHubIndexReason;
            } finally {
                movedV = saveV; movedPos = savePos; movedV2 = saveV2; movedPos2 = savePos2;
            }
        }

        // x into list if it is a current triangle at h with a box overlapping q, once per query
        void star_add(int x, int h, AxisAlignedBox3d q, List<int> list)
        {
            StarVisits++;
            if (x < 0 || x >= indexStamp.Length || indexStamp[x] == indexStampGen || Mesh.IsTriangle(x) == false)
                return;
            Index3i u = Mesh.GetTriangle(x);
            if (u.a != h && u.b != h && u.c != h)
                return;
            indexStamp[x] = indexStampGen;
            if (closed_overlap(box_now(u), q))
                list.Add(x);
        }

        // ---- O3b step 1: the hub's star in one query per evaluation (#1630, owner 2026-12-08, option (A) of #2378 section 7) ----
        //
        // An edit that contracts a vertex onto a hub h adds about deg(h) triangles at h, and each of them used to query the box
        // tree, which returns the whole star of h (every triangle at h has h's position in its box, and so has the added triangle):
        // deg(h)^2 neighbours in one evaluation, most of the rounding of the #1630 fan caps. For the added triangles at h, the
        // evaluation now
        // - queries the structure once with the union of their boxes (near: the same state afterwards, nothing changes it within
        //   an evaluation) and splits the result into star(h) and the rest;
        // - counts, per added triangle, |star(h)| plus its hits in a tree of the rest: the count of near, by construction;
        // - lists as neighbours its hits in the rest, and the triangles of star(h) that the star filter may not take: those whose
        //   range is wide, those that share a second corner with it, and those whose range comes near its own (a window over
        //   the star's ranges sorted by their start; every one of them is then decided by star_apart as before).
        // The neighbours left out are exactly the ones star_apart takes, so the same tests are made, in ascending id (the order
        // of hub queries): the same effort, the same stop, the same mesh. The hub is the vertex of this Apply's hubs shared by the
        // most non-degenerate added triangles, at least HubDegree, at its current position, with at least HubDegree edges now (the
        // star filter's condition)
        // for tests: Apply on this thread queries every added triangle alone (the reference: the results must be the same)
        [ThreadStatic] internal static bool NoHubBatchOnThisThread;
        bool useHubBatch = true;
        // for tests: the evaluations of the last Apply that used the batch, the queries it answered, and the triangles of a star
        // it did not list (the star filter would have taken them)
        internal long HubBatchEvaluations, HubBatchQueries, HubBatchSkippedStar, HubBatchTwoHubQueries;
        int batchHub = -1;
        bool batchBuilt;
        int batchStarCount;
        readonly List<int> batchNear = new List<int>(), batchRest = new List<int>(), batchStar = new List<int>(), batchWide = new List<int>();
        readonly List<int> batchHits = new List<int>();
        TriangleBoxTree batchRestTree;
        // the star's triangles with a range not wider than batchWidth, sorted by the start of their range
        double[] batchLo = new double[0];
        int[] batchIds = new int[0];
        int batchCount;
        double batchWidth;
        int[] batchStamp = new int[0];
        int batchStampGen;

        // the hub of this evaluation's batch, or -1
        int batch_hub(Triangle3d[] tris, bool[] degen)
        {
            if (hubAtStart == null || added.Count < gs.MeshRepairMetrics.HubDegree)
                return -1;
            var count = new Dictionary<int, int>();
            int best = -1, bestCount = 0;
            for (int i = 0; i < added.Count; ++i) {
                if (degen[i])
                    continue;
                Index3i t = added[i];
                for (int c = 0; c < 3; ++c) {
                    int v = t[c], n;
                    if (v >= hubAtStart.Length || hubAtStart[v] == false)
                        continue;
                    count.TryGetValue(v, out n);
                    count[v] = ++n;
                    if (n > bestCount || (n == bestCount && v < best)) { bestCount = n; best = v; }
                }
            }
            if (bestCount < gs.MeshRepairMetrics.HubDegree)
                return -1;
            // (one point for the added triangles and the star: not moved by the edit, or moved to its own position)
            if ((best == movedV && movedPos != Mesh.GetVertex(best)) || (best == movedV2 && movedPos2 != Mesh.GetVertex(best)))
                return -1;
            if (Mesh.GetVtxEdgeCount(best) < gs.MeshRepairMetrics.HubDegree)
                return -1;
            return best;
        }

        // the neighbours of the added triangle t (at the batch hub) into list, and the count near would give
        int batch_neighbours(Index3i t, ref Triangle3d T, Triangle3d[] tris, bool[] degen, HashSet<int> removedSet, List<int> list)
        {
            int h = batchHub;
            if (batchBuilt == false)
                build_batch(tris, degen);
            HubBatchQueries++;
            list.Clear();
            batchHits.Clear();
            batchRestTree?.Query(box(t), batchHits);
            foreach (int k in batchHits)
                list.Add(batchRest[k]);
            int count = batchStarCount + batchHits.Count;
            double lo, hi;
            int listed = list.Count;
            if (added_range(t, ref T, h, out lo, out hi) == false) {
                list.AddRange(batchStar);
            } else {
                if (++batchStampGen == int.MaxValue) {
                    Array.Clear(batchStamp, 0, batchStamp.Length);
                    batchStampGen = 1;
                }
                foreach (int x in batchWide)
                    batch_add(x, list);
                // (a slack far above the rounding of IntervalsOverlap's shifted ends; the decision is star_apart's)
                const double slack = 1e-9;
                for (int k = -1; k <= 1; ++k) {
                    double shift = k * 2 * Math.PI;
                    double from = lo - shift - batchWidth - slack, to = hi - shift + slack;
                    int a = lower_bound(batchLo, batchCount, from);
                    for (int j = a; j < batchCount && batchLo[j] <= to; ++j)
                        batch_add(batchIds[j], list);
                }
                // (sharing a second corner with t: star_apart decides nothing for them)
                for (int c = 0; c < 3; ++c) {
                    int w = t[c];
                    if (w == h || Mesh.IsVertex(w) == false)
                        continue;
                    foreach (int x in Mesh.VtxTrianglesItr(w)) {
                        Index3i u = Mesh.GetTriangle(x);
                        if (u.a == h || u.b == h || u.c == h)
                            batch_add(x, list);
                    }
                }
            }
            HubBatchSkippedStar += batchStarCount - (list.Count - listed);
            if (check)
                check_batch(t, ref T, count, list, removedSet);
            return count;
        }

        // t is answered by the batch: a corner at the batch hub and no other corner at a hub of this Apply (a triangle at two hubs
        // takes the query of its own, HubBatchTwoHubQueries)
        bool batch_query(Index3i t)
        {
            int h = batchHub;
            if (t.a != h && t.b != h && t.c != h)
                return false;
            bool[] hub = hubAtStart;
            for (int c = 0; c < 3; ++c)
                if (t[c] != h && t[c] < hub.Length && hub[t[c]]) {
                    HubBatchTwoHubQueries++;
                    return false;
                }
            return true;
        }

        // for tests: the added triangles tris (corners T) of an edit that removes nothing, at the current mesh: the batch hub is
        // chosen as in improves (the hubs taken from the mesh now, or kept from the last Apply), and every batched query is
        // checked against near and the star filter (check_batch throws). Returns the number of batched queries
        internal int HubBatchCheckForTests(List<Index3i> tris, Triangle3d[] T, bool hubsFromMesh = true)
        {
            if (hubsFromMesh)
                hubAtStart = hub_vertices();
            bool saveCheck = check;
            check = true;
            useStarFilter = useCanonicalOrder = useHubBatch = true;
            if (dirty == null || tree == null)
                rebuild_tree();
            begin_edit();
            added.AddRange(tris);
            var degen = new bool[T.Length];
            for (int i = 0; i < T.Length; ++i)
                degen[i] = ExactTriangleIntersection.IsDegenerate(ref T[i]);
            batchHub = batch_hub(T, degen);
            batchBuilt = false;
            int n = 0;
            var none = new HashSet<int>();
            try {
                for (int i = 0; i < T.Length; ++i)
                    if (degen[i] == false && batchHub >= 0 && batch_query(added[i])) {
                        batch_neighbours(added[i], ref T[i], T, degen, none, scratch);
                        n++;
                    }
            } finally {
                check = saveCheck;
                batchHub = -1;
                begin_edit();
            }
            return n;
        }

        // for tests: batch_query for t with the batch hub h (the hubs of the last Apply)
        internal bool BatchQueryForTests(Index3i t, int h)
        {
            int save = batchHub;
            batchHub = h;
            try { return batch_query(t); } finally { batchHub = save; }
        }

        void batch_add(int x, List<int> list)
        {
            if (batchStamp[x] == batchStampGen)
                return;
            batchStamp[x] = batchStampGen;
            list.Add(x);
        }

        static int lower_bound(double[] a, int n, double v)
        {
            int lo = 0, hi = n;
            while (lo < hi) {
                int mid = (lo + hi) >> 1;
                if (a[mid] < v) lo = mid + 1; else hi = mid;
            }
            return lo;
        }

        // the batch of this evaluation: one query with the union of the boxes of the added triangles at the hub
        void build_batch(Triangle3d[] tris, bool[] degen)
        {
            int h = batchHub;
            AxisAlignedBox3d all = AxisAlignedBox3d.Empty;
            for (int i = 0; i < added.Count; ++i) {
                Index3i t = added[i];
                if (degen[i] == false && (t.a == h || t.b == h || t.c == h))
                    all.Contain(box(t));
            }
            // (all the triangles at h: also those at a second hub, which query alone; a box that covers more changes no count)
            near(all, batchNear);
            batchStar.Clear(); batchRest.Clear(); batchWide.Clear();
            var restBoxes = new List<AxisAlignedBox3d>();
            int saveV = movedV, saveV2 = movedV2;
            movedV = movedV2 = -1;
            foreach (int x in batchNear) {
                Index3i u = Mesh.GetTriangle(x);
                if (u.a == h || u.b == h || u.c == h)
                    batchStar.Add(x);
                else {
                    batchRest.Add(x);
                    restBoxes.Add(box(u));
                }
            }
            movedV = saveV; movedV2 = saveV2;
            batchStarCount = batchStar.Count;
            batchRestTree = restBoxes.Count > 0 ? new TriangleBoxTree(restBoxes) : null;
            // the star's ranges (O3a's cache; h's basis fixed at its first use in the Apply, as there), sorted by their start;
            // the wide ones and those wider than 8 times the median width are listed with every query
            var widths = new List<double>();
            foreach (int x in batchStar)
                if (current_range(x, Mesh.GetTriangle(x), h))
                    widths.Add(rangeHi[x] - rangeLo[x]);
            widths.Sort();
            batchWidth = widths.Count > 0 ? 8 * widths[widths.Count / 2] : 0;
            if (batchLo.Length < batchStar.Count) {
                batchLo = new double[batchStar.Count];
                batchIds = new int[batchStar.Count];
            }
            batchCount = 0;
            foreach (int x in batchStar) {
                if (rangeOk[x] == false || !(rangeHi[x] - rangeLo[x] <= batchWidth))
                    batchWide.Add(x);
                else {
                    batchLo[batchCount] = rangeLo[x];
                    batchIds[batchCount++] = x;
                }
            }
            Array.Sort(batchLo, batchIds, 0, batchCount);
            if (batchStamp.Length < Mesh.MaxTriangleID)
                batchStamp = new int[Math.Max(Mesh.MaxTriangleID, 2 * batchStamp.Length)];
            batchBuilt = true;
            HubBatchEvaluations++;
        }

        // (CheckOnThisThread) the batch gives near's count, and every neighbour it leaves out is removed or taken by star_apart
        void check_batch(Index3i t, ref Triangle3d T, int count, List<int> list, HashSet<int> removedSet)
        {
            check_listed(t, ref T, count, list, removedSet);
        }

        // for tests (CheckOnThisThread): the queries whose charge was checked against near's neighbours
        internal long ChargeChecks;

        // (CheckOnThisThread) the effort the query of the added triangle t (the i-th) was charged is exactly the number of near's
        // neighbours of t that are not removed, not tested by the pass of the old partners and not taken by star_apart (#2478)
        void check_charge(int i, Index3i t, ref Triangle3d T, long charged, HashSet<int> removedSet)
        {
            var plain = new List<int>();
            near(box(t), plain);
            int saveHub = tHub;
            tHub = -1;
            long expected = 0;
            foreach (int x in plain) {
                if (removedSet.Contains(x))
                    continue;
                if (witnessTested.Count > 0 && witnessTested.Contains(witness_key(i, x)))
                    continue;
                if (useStarFilter && star_apart(t, ref T, x, Mesh.GetTriangle(x)))
                    continue;
                ++expected;
            }
            tHub = saveHub;
            if (charged != expected)
                throw new InvalidOperationException($"MeshRoundingRepair: the query of added triangle {i} was charged {charged} neighbours, near's neighbours it keeps are {expected}");
            ChargeChecks++;
        }

        // (CheckOnThisThread) list holds near's neighbours of t except those removed or taken by star_apart, and only those; and
        // near counts count of them (count -1: not checked)
        void check_listed(Index3i t, ref Triangle3d T, int count, List<int> list, HashSet<int> removedSet)
        {
            var plain = new List<int>();
            near(box(t), plain);
            if (count >= 0 && plain.Count != count)
                throw new InvalidOperationException($"MeshRoundingRepair: the hub batch counts {count} neighbours, near {plain.Count}");
            var listed = new HashSet<int>(list);
            int saveHub = tHub;
            tHub = -1;
            foreach (int x in plain) {
                if (listed.Contains(x) || removedSet.Contains(x))
                    continue;
                StarTakenNeighbours++;
                if (star_apart(t, ref T, x, Mesh.GetTriangle(x)) == false)
                    throw new InvalidOperationException($"MeshRoundingRepair: the hub batch left out triangle {x}, which the star filter does not take");
            }
            var near_ = new HashSet<int>(plain);
            foreach (int x in list)
                if (near_.Contains(x) == false)
                    throw new InvalidOperationException($"MeshRoundingRepair: the hub batch lists triangle {x}, which is no box neighbour");
            tHub = saveHub;
        }

        // the azimuth range of the added triangle t (proposed corners T) around h, in h's basis; false where it is wide
        bool added_range(Index3i t, ref Triangle3d T, int h, out double lo, out double hi)
        {
            Vector3d hp = Mesh.GetVertex(h), qa, qb;
            KeyValuePair<Vector3d, Vector3d> basis = hub_basis(h);
            link_of(t, ref T, h, hp, out qa, out qb);
            return gs.MeshStarIntersections.WedgeInterval(qa, qb, basis.Key, basis.Value, out lo, out hi);
        }

        // the azimuth range of the current triangle x = u around h, cached per triangle (rangeLo / rangeHi); false where it is
        // wide
        bool current_range(int x, Index3i u, int h)
        {
            if (x >= rangeHub.Length) {
                int size = Math.Max(Mesh.MaxTriangleID, 2 * x + 1);
                int old = rangeHub.Length;
                Array.Resize(ref rangeHub, size); Array.Resize(ref rangeLo, size); Array.Resize(ref rangeHi, size); Array.Resize(ref rangeOk, size);
                for (int k = old; k < size; ++k) rangeHub[k] = -1;
            }
            if (rangeHub[x] != h) {
                Vector3d hp = Mesh.GetVertex(h), qa, qb;
                KeyValuePair<Vector3d, Vector3d> basis = hub_basis(h);
                Triangle3d U = new Triangle3d(Mesh.GetVertex(u.a), Mesh.GetVertex(u.b), Mesh.GetVertex(u.c));
                link_of(u, ref U, h, hp, out qa, out qb);
                double l, hi;
                rangeOk[x] = gs.MeshStarIntersections.WedgeInterval(qa, qb, basis.Key, basis.Value, out l, out hi);
                rangeLo[x] = l; rangeHi[x] = hi;
                rangeHub[x] = h;
            }
            return rangeOk[x];
        }

        // for tests: star_apart for the added triangle t with the corners T and the current triangle x, with vertex v proposed
        // at p (v -1: none), as the new loop calls it for the first neighbour of t
        internal bool StarApartForTests(Index3i t, Triangle3d T, int x, int v = -1, Vector3d p = default(Vector3d))
        {
            int sv = movedV;
            Vector3d sp = movedPos;
            movedV = v; movedPos = p;
            tHub = -1;
            try {
                return star_apart(t, ref T, x, Mesh.GetTriangle(x));
            } finally {
                movedV = sv; movedPos = sp;
            }
        }

        // for tests: a vertex moved by set_vertex alone (no mark_dirty), and a triangle marked dirty alone
        internal void SetVertexForTests(int v, Vector3d p) { set_vertex(v, p); }
        internal void MarkDirtyForTests(int tid) { mark_dirty(tid); }

        // the old side of improves by box queries and pair tests, as before the partner lists (with movedV -1: the current
        // geometry): the intersecting pairs of the removed triangles with their box neighbours, a pair of two removed ones
        // once, and the box neighbours counted (tests, added to enumeratedNeighbours by the caller)
        [MethodImpl(JitHints.Optimize)]
        int old_side_loop(HashSet<int> removedSet, out long tests, bool charge = true)
        {
            int oldI = 0;
            tests = 0;
            for (int i = 0; i < removed.Count; ++i) {
                int r = removed[i];
                Index3i t = Mesh.GetTriangle(r);
                Triangle3d T = triangle(t);
                if (ExactTriangleIntersection.IsDegenerate(ref T))
                    continue;
                near(box(t), scratch);
                tests += scratch.Count;
                foreach (int x in scratch) {
                    if (x == r || (removedSet.Contains(x) && x < r))
                        continue;
                    Index3i u = Mesh.GetTriangle(x);
                    Triangle3d U = triangle(u);
                    if (ExactTriangleIntersection.IsDegenerate(ref U))
                        continue;
                    if (charge) { ExactPairTests++; ExactPairTestsOld++; log_test(x); }
                    if (intersects(t, ref T, u, ref U))
                        oldI++;
                }
            }
            return oldI;
        }

        // the evaluation of the proposed edit (improves_core), with the record of its intersecting pairs for commit_partners
        bool improves(double displacement = 0, double surface = 0, bool hasSurface = false, bool removesContact = false)
        {
            recordPending = false;
            recordPairs.Clear();
            lastEvalCached = false;
            rejectedBy = RejectNoGain;
            if (RejectFoldingEdits && edit_adds_down_facing()) {
                // (a refused edit returns before diag_note: the diagnostics do not count it; FoldEditsRejected does)
                FoldEditsRejected++;
                return false;
            }
            bool accepted = improves_core(displacement, surface, hasSurface, removesContact);
            if (accepted && AllowPartJumpsOnThisThread == false && (jumps_over_part() || part_moves_in())) {
                PartJumpsRefused++;
                rejectedBy = RejectNewDefect;
                accepted = false;
            }
            // (diagnostics, #1047: read only, after the decision)
            if (diagRec != null)
                diag_note(accepted);
            if (accepted && lastEvalCached)
                CachedAccepts++;
            if (accepted && usePartners && Script == null) {
                recordPending = true;
                recordAt = meshEdits;
            }
            return accepted;
        }

        // (RejectFoldingEdits: the added triangles at their proposed corners, the removed ones at their stored corners)
        bool edit_adds_down_facing()
        {
            var add = new Triangle3d[added.Count];
            for (int i = 0; i < add.Length; ++i)
                add[i] = triangle(added[i]);
            var rem = new Triangle3d[removed.Count];
            for (int i = 0; i < rem.Length; ++i) {
                Index3i r = Mesh.GetTriangle(removed[i]);
                rem[i] = new Triangle3d(Mesh.GetVertex(r.a), Mesh.GetVertex(r.b), Mesh.GetVertex(r.c));
            }
            return AddsDownFacingTriangle(add, rem);
        }

        // (strictly down-facing: the exact orientation of the xy projection is clockwise, ie the normal has a negative z; vertical and degenerate triangles are not)
        static bool IsDownFacing(ref Triangle3d t)
        {
            return ExactPredicates.Orient2d(new Vector2d(t.V0.x, t.V0.y), new Vector2d(t.V1.x, t.V1.y), new Vector2d(t.V2.x, t.V2.y)) < 0;
        }

        // the xy area of the strictly down-facing triangles (sign exact, the area itself in doubles); mag is the sum of the absolute products it was made from
        // (the scale of the rounding error of the area, which cancels in a thin triangle)
        static double DownArea(Triangle3d[] ts, out bool any, out double mag)
        {
            any = false;
            mag = 0;
            double sum = 0;
            for (int i = 0; i < ts.Length; ++i) {
                if (IsDownFacing(ref ts[i]) == false)
                    continue;
                any = true;
                double p = (ts[i].V1.x - ts[i].V0.x) * (ts[i].V2.y - ts[i].V0.y), q = (ts[i].V1.y - ts[i].V0.y) * (ts[i].V2.x - ts[i].V0.x);
                sum -= 0.5 * (p - q);
                mag += 0.5 * (Math.Abs(p) + Math.Abs(q));
            }
            return sum;
        }

        // an edit adds down-facing area (RejectFoldingEdits): the added triangles have a down-facing one and more down-facing xy area than the removed ones, which
        // keeps a sliver that was already down-facing from excusing a large new overhang. The areas are doubles: the added area has to exceed the removed one by
        // more than the rounding error of both (16 units in the last place of the sum of the products they are made of), so a retriangulation that keeps the
        // down-facing area (a flip of a flat bottom, at any coordinates) is not refused for the rounding of its two sums
        // (16 units is a rigorous bound of the rounding of the sums for up to about 12 down-facing triangles per side; a larger star may err either way, a false refusal or a growth just above the tolerance passing)
        internal static bool AddsDownFacingTriangle(Triangle3d[] added, Triangle3d[] removed)
        {
            double a = DownArea(added, out bool anyAdded, out double magA);
            if (anyAdded == false)
                return false;
            double r = DownArea(removed, out bool anyRemoved, out double magR);
            return anyRemoved == false || a > r + 16 * 1.1102230246251565e-16 * (magA + magR);
        }

        // (displacement: how far a vertex moves; surface, if hasSurface: a bound on how far the surface moves, for flips
        // and zips)
        [MethodImpl(JitHints.Optimize)]
        bool improves_core(double displacement, double surface, bool hasSurface, bool removesContact)
        {
            // the drift bound first (it does not count as an evaluation)
            // (a bound that is NaN, eg from distances that overflow, rejects the edit)
            double step = hasSurface ? surface : displacement;
            // (the bound of the edit's component: edits stay within one; every edit removes a triangle, an edit without
            // one would get a NaN bound and be rejected)
            double bound = removed.Count > 0 ? maxLength_of(Mesh.GetTriangle(removed[0]).a) : double.NaN;
            if (within_bound(proposed_drift(step), bound) == false) {
                rejectedBy = RejectDrift;
                return false;
            }
            // (read by try_collapse after an accept only: every path that returns true below sets it or has just cleared it, the Script one included)
            lastAcceptWasNeutral = false;
            if (Script != null)
                return true;
            // (for tests: a proposal within the bound that arrives after the limit; none with the stop)
            if (EvaluationLimitReached)
                ProposalsPastTheLimit++;
            effortLog?.Add(pairTests);
            if (++evaluations > maxEvaluations || pairTests > pairBudget) {
                if (EvaluationLimitReached == false)
                    StoppedByPairTests = pairTests > pairBudget;
                EvaluationLimitReached = true;
                rejectedBy = RejectLimit;
                return false;
            }
            // (every rejection below adds a defect, unless it is marked as one that removes none: rejectedBy)
            rejectedBy = RejectNewDefect;
            int saveV = movedV, saveV2 = movedV2;
            Vector3d savePos = movedPos, savePos2 = movedPos2;
            // (SharedPositionsTouch: a vertex moved onto other vertices would touch them uncounted; the two vertices of a joint move
            // onto one position would touch each other)
            List<int> there;
            if (atPosition != null && saveV >= 0 && savePos != Mesh.GetVertex(saveV) && atPosition.TryGetValue(key(savePos), out there))
                foreach (int u in there)
                    if (u != saveV && u != saveV2 && u != vanishing)
                        return false;
            if (atPosition != null && saveV2 >= 0 && savePos2 != Mesh.GetVertex(saveV2) && atPosition.TryGetValue(key(savePos2), out there))
                foreach (int u in there)
                    if (u != saveV && u != saveV2)
                        return false;
            if (saveV2 >= 0 && movedTogether == false && key(savePos) == key(savePos2))
                return false;
            // the cheap tests first: degenerate triangles and orientation, then the intersections
            movedV = movedV2 = -1;
            int oldI = 0, oldB = 0;
            var oldCross = new Vector3d[removed.Count];
            Vector3d crossSum = Vector3d.Zero;
            for (int i = 0; i < removed.Count; ++i) {
                Index3i t = Mesh.GetTriangle(removed[i]);
                Triangle3d T = triangle(t);
                oldCross[i] = (T.V1 - T.V0).Cross(T.V2 - T.V0);
                if (is_bad(t))
                    oldB++;
                // (slivers just above the degenerate area, and triangles not higher than twice the displacement
                // of the edit, may turn over: tiny folds, intersections are checked)
                double longest = Math.Max(T.V0.Distance(T.V1), Math.Max(T.V1.Distance(T.V2), T.V2.Distance(T.V0)));
                // (a joint move: the displacement of this triangle is that of its own moved corners, not the larger of the two moves)
                double own = saveV2 < 0 ? displacement : own_displacement(t, saveV, savePos, saveV2, savePos2);
                if (oldCross[i].Length < 2 * OrientedArea * sizeArea_of(t.a) || oldCross[i].Length <= 2 * own * longest)
                    oldCross[i] = Vector3d.Zero;
                else
                    crossSum += oldCross[i];
            }
            movedV = saveV; movedPos = savePos; movedV2 = saveV2; movedPos2 = savePos2;
            int newI = 0, newB = 0;
            var tris = new Triangle3d[added.Count];
            var degen = new bool[added.Count];
            for (int i = 0; i < added.Count; ++i) {
                Index3i t = added[i];
                tris[i] = triangle(t);
                Vector3d cross = (tris[i].V1 - tris[i].V0).Cross(tris[i].V2 - tris[i].V0);
                // the replaced triangle's orientation (unless it is a sliver), for flips that of both
                Vector3d reference = (addedFrom[i] >= 0) ? oldCross[addedFrom[i]] : crossSum;
                if (cross.Dot(reference) <= 0 && reference != Vector3d.Zero)
                    return false;
                if (is_bad(t))
                    newB++;
                degen[i] = ExactTriangleIntersection.IsDegenerate(ref tris[i]);
                if (newB > oldB)
                    return false;
            }

            movedV = movedV2 = -1;
            var removedSet = new HashSet<int>(removed);
            farOf = -1;
            // (the same triangles were evaluated for the last proposal, eg a move by another distance: the same count)
            bool cached = version == cacheVersion && removed.Count == cacheRemoved.Count;
            for (int i = 0; cached && i < removed.Count; ++i)
                cached = removed[i] == cacheRemoved[i];
            if (cached)
                oldI = cacheOldI;
            lastEvalCached = cached;
            if (cached == false && usePartners && partnersAt == meshEdits) {
                // (the box neighbours counted as the old loop counts them; the intersecting ones read from the lists)
                long tests = 0;
                for (int i = 0; i < removed.Count; ++i) {
                    int r = removed[i];
                    Index3i t = Mesh.GetTriangle(r);
                    Triangle3d T = triangle(t);
                    if (ExactTriangleIntersection.IsDegenerate(ref T))
                        continue;
                    // (#2478 lever 2: no count of the box neighbours, which the lists make unneeded; near's structures as the count
                    // would leave them)
                    if (legacyEffort)
                        tests += near_count(box(t));
                    else
                        sync_near();
                    List<int> list;
                    if (partners.TryGetValue(r, out list))
                        foreach (int x in list)
                            if (x != r && (removedSet.Contains(x) == false || x > r))
                                oldI++;
                }
                if (check) {
                    long loopTests;
                    int loopI = old_side_loop(removedSet, out loopTests, charge: false);
                    if (loopI != oldI || (legacyEffort && loopTests != tests))
                        throw new InvalidOperationException($"MeshRoundingRepair: the partner lists give {oldI} intersections and {tests} pair tests, the old loop {loopI} and {loopTests}");
                }
                if (legacyEffort)
                    enumeratedNeighbours += tests;
                PartnerOldSides++;
            } else if (cached == false) {
                // (#2478 lever 2: the old side's box neighbours are not counted, as from the partner lists; its exact tests are)
                long tests;
                oldI = old_side_loop(removedSet, out tests);
                if (legacyEffort)
                    enumeratedNeighbours += tests;
                LoopOldSides++;
            }
            cacheVersion = version; cacheOldI = oldI;
            cacheRemoved.Clear(); cacheRemoved.AddRange(removed);
            movedV = saveV; movedPos = savePos; movedV2 = saveV2; movedPos2 = savePos2;
            // (with as many degenerate triangles as before, it must remove an intersection)
            // (the final stage: a contraction that keeps the counts, AcceptNeutralContractionsInStage; the checks above and below already
            // reject every edit with more degenerate triangles or more intersections than before)
            bool neutral = AcceptNeutralContractionsInStage && followRuleLocks && vanishing >= 0;
            if (newB == oldB && oldI == 0 && removesContact == false && neutral == false) {
                rejectedBy = RejectNoGain;
                return false;
            }
            // (the pairs that refused the last edits, before anything else)
            bool tieRefused = useTieExit && TieCannotBeAccepted(newB, oldB, removesContact, neutral);
            int enough = tieRefused ? oldI : oldI + 1;
            bool blocked = useBlockers && refusedInARow >= BlockersAfter && blockers.Count >= enough && blocked_again(tris, degen, removedSet, enough);
            if (blocked && check == false) {
                newSideStart = ExactPairTests;
                ExactPairTests += enough;
                return count_exit(oldI, enough, tieRefused);
            }
            if (blocked) {
                blockedEnough = enough;
                blockedPairTests = ExactPairTests;
                blockedAddedTests = ExactPairTestsAdded;
                blockedNeighbours = enumeratedNeighbours;
                blockedScanUnits = scanUnits;
                blockedWitnessTests = WitnessTests; blockedWitnessHits = WitnessHits; blockedWitnessExits = WitnessExits;
            }
            added_star_pairs(tris, degen);
            if (check && addedStar != null)
                check_added_star_pairs(tris, degen);
            batchHub = useHubBatch && useStarFilter && useCanonicalOrder ? batch_hub(tris, degen) : -1;
            newSideStart = ExactPairTests;
            batchBuilt = false;
            witnessTested.Clear();
            // (the tie exit: where a tie cannot be accepted, the count stops at oldI - 1)
            bool tieExit = useTieExit && TieCannotBeAccepted(newB, oldB, removesContact, neutral);
            int limit = tieExit ? oldI - 1 : oldI;
            // (CheckOnThisThread: the exit fires exactly where the decision on a tie, newI == oldI, is a rejection)
            if (check && useTieExit && tieExit != (Accepts(oldI, newB, oldI, oldB, removesContact, neutral) == false))
                throw new InvalidOperationException("MeshRoundingRepair check: the tie exit (" + tieExit + ") disagrees with the decision on a tie, newB "
                    + newB + ", oldB " + oldB + ", removesContact " + removesContact + ", neutral " + neutral);
            if (TieKindsOnThisThread != null && oldI > 0 && newB == oldB) {
                if (neutral) TieKindsOnThisThread[0]++;
                if (removesContact) TieKindsOnThisThread[1]++;
            }
            if (useOldPartnersFirst && usePartners && partnersAt == meshEdits && oldI > 0
                && witness_pass(tris, degen, removedSet, ref newI, limit) == false)
                return count_exit(oldI, newI, tieExit);
            for (int i = 0; i < added.Count; ++i) {
                if (degen[i])
                    continue;
                Index3i t = added[i];
                // (#2478 lever 2: the effort counts the neighbours the loop below keeps, those not removed and not taken by the
                // star filter: every way of listing them lists those, so the count does not depend on it. A query of near also
                // counts those the filter takes: near lists every one of them, the hub's whole star, and the count must bound
                // that work)
                bool nearListed = false;
                if (batchHub >= 0 && batch_query(t)) {
                    int count = batch_neighbours(t, ref tris[i], tris, degen, removedSet, scratch);
                    if (legacyEffort)
                        enumeratedNeighbours += count;
                    else
                        scanUnits += Mesh.GetVtxEdgeCount(batchHub);
                } else if (hub_index_neighbours(t, ref tris[i], scratch)) {
                    if (legacyEffort == false)
                        scanUnits += Mesh.GetVtxEdgeCount(lastIndexHub);
                    if (check)
                        check_listed(t, ref tris[i], -1, scratch, removedSet);
                } else {
                    near(box(t), scratch);
                    nearListed = true;
                    if (legacyEffort)
                        enumeratedNeighbours += scratch.Count;
                }
                bool hubQuery = has_hub_corner(t);
                if (ReverseHubQueriesOnThisThread && hubQuery)
                    scratch.Reverse();
                if (hubQuery)
                    hubQueries++;
                bool ordered = useCanonicalOrder && hubQuery;
                if (ordered) {
                    CanonicalOrderQueries++;
                    OrderedQueriesOnThisThread?.Add(t);
                }
                List<Index2i> hubTestLog = hubQuery ? HubQueryTestsOnThisThread : null;
                tHub = -1;
                // (ordered: the neighbours that pass the filters below are collected first and tested in ascending id; the
                // filters decide each neighbour alone, so the tests made are the same set, and the sort is over the few that
                // are tested, not the whole star)
                toTest.Clear();
                long chargedBefore = enumeratedNeighbours;
                foreach (int x in scratch) {
                    if (removedSet.Contains(x))
                        continue;
                    // (tested by the pass of the old partners: counted there, once, as an exact test; not as a neighbour, so that the
                    // charge does not depend on whether the listing holds it)
                    if (witnessTested.Count > 0 && witnessTested.Contains(witness_key(i, x)))
                        continue;
                    if (legacyEffort == false)
                        enumeratedNeighbours++;
                    Index3i u = Mesh.GetTriangle(x);
                    // (a wedge of a hub's star that t shares only the hub with, apart from t in azimuth: not intersecting, the
                    // answer of the test below, degenerate or not; with CheckOnThisThread the test confirms it)
                    if (useStarFilter && star_apart(t, ref tris[i], x, u)) {
                        StarSkippedPairs++;
                        if (legacyEffort == false && nearListed == false) {
                            enumeratedNeighbours--;
                            if (check)
                                StarTakenNeighbours++;
                        }
                        if (check) {
                            Triangle3d C = triangle(u);
                            if (ExactTriangleIntersection.IsDegenerate(ref C) == false && intersects(t, ref tris[i], u, ref C))
                                throw new InvalidOperationException("MeshRoundingRepair: the star filter took an intersecting pair from the pair test");
                        }
                        continue;
                    }
                    // (the moved vertex's triangles are all removed: u has the current geometry)
                    Triangle3d U = triangle(u);
                    if (ExactTriangleIntersection.IsDegenerate(ref U))
                        continue;
                    if (far_apart(i, t, ref tris[i], u, ref U))
                        continue;
                    if (ordered) {
                        toTest.Add(x);
                        continue;
                    }
                    ExactPairTests++;
                    log_test(x);
                    hubTestLog?.Add(new Index2i((int)hubQueries, x));
                    if (intersects(t, ref tris[i], u, ref U)) {
                        if (++newI > limit) { keep_blockers(i, x); return count_exit(oldI, newI, tieExit); }
                        if (recording) recordPairs.Add(new Index2i(i, x));
                    }
                }
                if (check && legacyEffort == false && nearListed == false)
                    check_charge(i, t, ref tris[i], enumeratedNeighbours - chargedBefore, removedSet);
                if (ordered) {
                    toTest.Sort();
                    foreach (int x in toTest) {
                        Index3i u = Mesh.GetTriangle(x);
                        Triangle3d U = triangle(u);
                        ExactPairTests++;
                        log_test(x);
                        hubTestLog?.Add(new Index2i((int)hubQueries, x));
                        if (intersects(t, ref tris[i], u, ref U)) {
                            if (++newI > limit) { keep_blockers(i, x); return count_exit(oldI, newI, tieExit); }
                            if (recording) recordPairs.Add(new Index2i(i, x));
                        }
                    }
                }
                if (added_pairs(i, tris, degen, ref newI, limit) == false)
                    return count_exit(oldI, newI, tieExit);
            }
            // (an edit that removes a contact may keep the counts)
            bool better = newI + newB < oldI + oldB;
            refusedInARow = 0;
            lastAcceptWasNeutral = better == false && neutral && removesContact == false && newI + newB <= oldI + oldB;
            // (here newI and newB are at most oldI and oldB: a rejection removes no defect and adds none)
            rejectedBy = RejectNoGain;
            if (blocked)
                throw new InvalidOperationException("MeshRoundingRepair check: a kept pair refuses an edit that the full count does not");
            return Accepts(newI, newB, oldI, oldB, removesContact, neutral);
        }

        // how far the corners of triangle t that are u (to pu) or w (to pw) move: a joint move turns a triangle over only as far as its own
        // corners move
        internal double own_displacement(Index3i t, int u, Vector3d pu, int w, Vector3d pw)
        {
            double d = 0;
            for (int k = 0; k < 3; ++k) {
                if (t[k] == u) d = Math.Max(d, pu.Distance(Mesh.GetVertex(u)));
                if (t[k] == w) d = Math.Max(d, pw.Distance(Mesh.GetVertex(w)));
            }
            return d;
        }

        // the edits of Script (for tests), then the check of every bound in check mode
        void run_script()
        {
            ScriptAccepted.Clear();
            foreach (ScriptEdit e in Script) {
                bool ok;
                switch (e.Kind) {
                    case ScriptKind.Collapse: ok = try_collapse(e.A, e.B, e.P); break;
                    case ScriptKind.Move: ok = try_move(e.A, e.P); break;
                    case ScriptKind.MovePair: ok = try_move_pair(e.A, e.P, e.B, e.Q); break;
                    case ScriptKind.Measure: ok = measure_at(e.A); break;
                    case ScriptKind.Flip: ok = try_flip(Mesh.FindEdge(e.A, e.B)); break;
                    default: ok = try_remove_vertex(e.A); break;
                }
                ScriptAccepted.Add(ok);
            }
            if (check)
                check_all_bounds();
        }

        // list ghost g at v (a ghost is listed once at each distinct vertex it lies on)
        void ghost_add(int v, Ghost g)
        {
            List<Ghost> list;
            if (ghostsAt.TryGetValue(v, out list) == false)
                ghostsAt[v] = list = new List<Ghost>();
            list.Add(g);
        }

        // list a new ghost at each distinct vertex it lies on
        void ghost_list(Ghost g)
        {
            ghost_add(g.at.a, g);
            if (g.at.b != g.at.a)
                ghost_add(g.at.b, g);
            if (g.at.c != g.at.a && g.at.c != g.at.b)
                ghost_add(g.at.c, g);
        }

        // take a lost ghost off the lists of its vertices
        void ghost_unlist(Ghost g)
        {
            List<Ghost> list;
            for (int k = 0; k < 3; ++k)
                if (ghostsAt.TryGetValue(g.at[k], out list))
                    list.Remove(g);
        }

        // the record of triangle t: its corners now, with the carried bound carry
        void set_reference(int t, double carry)
        {
            if (t >= refCarry.Length) {
                int n = Math.Max(2 * refCarry.Length, t + 1);
                Array.Resize(ref refCarry, n);
                Array.Resize(ref refAnchor, 3 * n);
            }
            Index3i tv = Mesh.GetTriangle(t);
            refAnchor[3 * t] = Mesh.GetVertex(tv.a); refAnchor[3 * t + 1] = Mesh.GetVertex(tv.b); refAnchor[3 * t + 2] = Mesh.GetVertex(tv.c);
            refCarry[t] = carry;
        }

        // the records of the triangles (anchors and carried bounds), to put back if an edit is undone
        KeyValuePair<Vector3d[], double>[] save_references(List<int> tids)
        {
            var saved = new KeyValuePair<Vector3d[], double>[tids.Count];
            for (int i = 0; i < tids.Count; ++i) {
                int t = tids[i];
                saved[i] = new KeyValuePair<Vector3d[], double>(new[] { refAnchor[3 * t], refAnchor[3 * t + 1], refAnchor[3 * t + 2] }, refCarry[t]);
            }
            return saved;
        }

        // triangle t, appended again with its old corners in their old order, gets its record back
        void restore_reference(int t, KeyValuePair<Vector3d[], double> saved)
        {
            set_reference(t, saved.Value);
            refAnchor[3 * t] = saved.Key[0]; refAnchor[3 * t + 1] = saved.Key[1]; refAnchor[3 * t + 2] = saved.Key[2];
        }

        // the proposed edit (improves) was applied. A displacement edit keeps every reference: the triangles keep their
        // ids and the order of their corners through the contraction; the collapsed triangles become ghosts, and the
        // ghosts of the vanishing vertex are now at the kept one. Any other edit: the added triangles (their ids in
        // addedIds, set by the edit) get their corners now as anchors and the edit's drift as carried bound, and the
        // lost ghosts are dropped (their bound is part of that drift)
        void commit_drift()
        {
            commit_partners();
            if (editMoves) {
                if (check) {
                    for (int i = 0; i < added.Count; ++i) {
                        int t = removed[addedFrom[i]];
                        if (Mesh.IsTriangle(t) == false || Mesh.GetTriangle(t) != added[i])
                            throw new InvalidOperationException("MeshRoundingRepair check: triangle " + t + " did not keep its corners' order, " + added[i]);
                    }
                }
                List<Ghost> list;
                if (editGone >= 0 && ghostsAt.TryGetValue(editGone, out list)) {
                    // (the ghosts at both vertices are listed at both; the shorter list goes into the longer one)
                    var shared = new HashSet<Ghost>();
                    foreach (Ghost g in list) {
                        if (g.at.a == editKept || g.at.b == editKept || g.at.c == editKept)
                            shared.Add(g);
                        g.at = new Index3i(g.at.a == editGone ? editKept : g.at.a, g.at.b == editGone ? editKept : g.at.b, g.at.c == editGone ? editKept : g.at.c);
                    }
                    List<Ghost> keptList;
                    if (ghostsAt.TryGetValue(editKept, out keptList) == false)
                        ghostsAt[editKept] = list;
                    else if (list.Count > keptList.Count) {
                        foreach (Ghost g in keptList)
                            if (shared.Contains(g) == false)
                                list.Add(g);
                        ghostsAt[editKept] = list;
                    } else
                        foreach (Ghost g in list)
                            if (shared.Contains(g) == false)
                                keptList.Add(g);
                    ghostsAt.Remove(editGone);
                }
                foreach (Ghost g in editGhosts) {
                    ghost_list(g);
                    GhostsMade++;
                }
                if (check) {
                    check_bounds(editKeptMoved);
                    check_ghosts(editKept);
                    if (editKept2 >= 0)
                        check_ghosts(editKept2);
                    if (editGone >= 0 && ghostsAt.ContainsKey(editGone))
                        throw new InvalidOperationException("MeshRoundingRepair check: ghosts left at the vanished vertex " + editGone);
                }
            } else {
                if (addedIds.Count != added.Count)
                    throw new InvalidOperationException("MeshRoundingRepair: the ids of the added triangles are not known");
                foreach (Ghost g in editLost) {
                    g.lost = true;
                    ghost_unlist(g);
                    GhostsLost++;
                }
                for (int i = 0; i < added.Count; ++i) {
                    int t = addedIds[i];
                    if (check && (Mesh.IsTriangle(t) == false || Mesh.GetTriangle(t) != added[i]))
                        throw new InvalidOperationException("MeshRoundingRepair check: the added triangle " + added[i] + " is not triangle " + t + " after the edit");
                    set_reference(t, editDrift);
                }
                if (check) {
                    // (every ghost at a vertex of the edit is still on a vertex or an edge of the mesh: a lost one
                    // that the proposal missed is caught here, also at a vertex the edit removed)
                    foreach (int v in editCorners)
                        check_ghosts(v);
                    foreach (Index3i tv in added)
                        for (int k = 0; k < 3; ++k)
                            check_ghosts(tv[k]);
                }
            }
            MaxDrift = Math.Max(MaxDrift, editDrift);
        }

        // (check mode) after a displacement edit: the bounds it changed, computed from the mesh, do not exceed its
        // drift: the triangles that kept their reference, and every triangle at the kept vertex if it moved, and every
        // ghost at the kept vertex
        void check_bounds(bool keptMoved)
        {
            var tids = new List<int>();
            for (int i = 0; i < added.Count; ++i)
                tids.Add(removed[addedFrom[i]]);
            if (keptMoved)
                tids.AddRange(Mesh.VtxTrianglesItr(editKept));
            if (keptMoved && editKept2 >= 0)
                tids.AddRange(Mesh.VtxTrianglesItr(editKept2));
            foreach (int t in tids) {
                Index3i tv = Mesh.GetTriangle(t);
                double b = triangle_bound(t, Mesh.GetVertex(tv.a), Mesh.GetVertex(tv.b), Mesh.GetVertex(tv.c));
                if (!(b <= editDrift))
                    throw new InvalidOperationException("MeshRoundingRepair check: the bound " + b + " of triangle " + t + " exceeds the edit's drift " + editDrift);
            }
            List<Ghost> list;
            foreach (int kept in new[] { editKept, editKept2 })
                if (kept >= 0 && ghostsAt.TryGetValue(kept, out list))
                    foreach (Ghost g in list)
                        if (!(ghost_bound(g, -1, -1, Vector3d.Zero) <= editDrift))
                            throw new InvalidOperationException("MeshRoundingRepair check: the bound of the ghost at " + g.at + " exceeds the edit's drift " + editDrift);
        }

        // (check mode) every ghost at v lies on a vertex or an edge of the mesh, v among its vertices, and is not lost
        void check_ghosts(int v)
        {
            List<Ghost> list;
            if (ghostsAt.TryGetValue(v, out list) == false)
                return;
            foreach (Ghost g in list) {
                int u = g.at.a, w = (g.at.b != u) ? g.at.b : g.at.c;
                if (g.lost || (u != v && w != v) || (g.at.c != u && g.at.c != w) || Mesh.IsVertex(u) == false || Mesh.IsVertex(w) == false
                    || (u != w && Mesh.FindEdge(u, w) < 0))
                    throw new InvalidOperationException("MeshRoundingRepair check: the ghost at " + g.at + " is not on a vertex or an edge of the mesh");
            }
        }

        // (check mode, after the edits) every bound of a triangle and of a ghost, recomputed from the mesh, is at most
        // MaxDrift, and every ghost lies on a vertex or an edge of the mesh
        void check_all_bounds()
        {
            foreach (int t in Mesh.TriangleIndices()) {
                Index3i tv = Mesh.GetTriangle(t);
                double b = triangle_bound(t, Mesh.GetVertex(tv.a), Mesh.GetVertex(tv.b), Mesh.GetVertex(tv.c));
                if (!(b <= MaxDrift))
                    throw new InvalidOperationException("MeshRoundingRepair check: the bound " + b + " of triangle " + t + " exceeds MaxDrift " + MaxDrift);
            }
            foreach (KeyValuePair<int, List<Ghost>> e in ghostsAt) {
                check_ghosts(e.Key);
                foreach (Ghost g in e.Value)
                    if (!(ghost_bound(g, -1, -1, Vector3d.Zero) <= MaxDrift))
                        throw new InvalidOperationException("MeshRoundingRepair check: the bound of the ghost at " + g.at + " exceeds MaxDrift " + MaxDrift);
            }
        }

        // are a, b, c, d in one plane with the segments a-b and c-d crossing properly (exact): then (a, b, c), (b, a, d)
        // and (c, d, b), (d, c, a) cover the same convex quad
        static bool flat_convex(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            if (ExactPredicates.Orient3d(a, b, c, d) != 0)
                return false;
            for (int k = 0; k < 3; ++k) {
                Vector2d a2 = drop(a, k), b2 = drop(b, k), c2 = drop(c, k), d2 = drop(d, k);
                int o1 = ExactPredicates.Orient2d(a2, b2, c2), o2 = ExactPredicates.Orient2d(a2, b2, d2);
                int o3 = ExactPredicates.Orient2d(c2, d2, a2), o4 = ExactPredicates.Orient2d(c2, d2, b2);
                if (o1 == 0 && o2 == 0 && o3 == 0 && o4 == 0)
                    continue;       // (this projection maps the plane to a line)
                return o1 * o2 < 0 && o3 * o4 < 0;
            }
            return false;
        }

        static Vector2d drop(Vector3d v, int axis)
        {
            return (axis == 0) ? new Vector2d(v.y, v.z) : (axis == 1) ? new Vector2d(v.z, v.x) : new Vector2d(v.x, v.y);
        }

        // distance of the segments p0-p1 and q0-q1 (Ericson, Real-Time Collision Detection, 5.1.9; either may have zero
        // length)
        static double segments_distance(Vector3d p0, Vector3d p1, Vector3d q0, Vector3d q1)
        {
            Vector3d d1 = p1 - p0, d2 = q1 - q0, r = p0 - q0;
            double a = d1.LengthSquared, e = d2.LengthSquared, f = d2.Dot(r);
            double s, t;
            if (a <= 0 && e <= 0) {
                s = t = 0;
            } else if (a <= 0) {
                s = 0;
                t = MathUtil.Clamp(f / e, 0, 1);
            } else {
                double c = d1.Dot(r);
                if (e <= 0) {
                    t = 0;
                    s = MathUtil.Clamp(-c / a, 0, 1);
                } else {
                    double b = d1.Dot(d2), denom = a * e - b * b;
                    s = (denom > 0) ? MathUtil.Clamp((b * f - c * e) / denom, 0, 1) : 0;
                    t = (b * s + f) / e;
                    if (t < 0) {
                        t = 0;
                        s = MathUtil.Clamp(-c / a, 0, 1);
                    } else if (t > 1) {
                        t = 1;
                        s = MathUtil.Clamp((b - c) / a, 0, 1);
                    }
                }
            }
            // (any pair of points on the segments bounds the distance from above; these are the nearest up to rounding)
            return (p0 + s * d1).Distance(q0 + t * d2);
        }

        // distance of p to the segment a-b
        static double segment_distance(Vector3d p, Vector3d a, Vector3d b)
        {
            Vector3d ab = b - a;
            double l2 = ab.LengthSquared;
            double t = (l2 > 0) ? MathUtil.Clamp((p - a).Dot(ab) / l2, 0, 1) : 0;
            return p.Distance(a + t * ab);
        }

        // an upper bound of the distance of p to the triangle (a, b, c): to its nearest edge
        static double triangle_distance_bound(Vector3d p, Vector3d a, Vector3d b, Vector3d c)
        {
            return Math.Min(segment_distance(p, a, b), Math.Min(segment_distance(p, b, c), segment_distance(p, c, a)));
        }

        // (where the coordinates are coarse only with FixedWhereCoarse)
        bool is_fixed(int v)
        {
            return (coarse_at(v) == false || FixedWhereCoarse) && FixedVertexF != null && FixedVertexF(v);
        }

        // contracting edge eid = (a, b), b kept at p, keeps the boundary curve (see class comment): a boundary
        // vertex keeps its coordinates and vanishes only along a boundary edge, no edge between two boundary
        // vertices across the interior, no bowties
        bool collapse_keeps_boundary(int a, int b, int eid, Vector3d p)
        {
            if (Mesh.IsBowtieVertex(a) || Mesh.IsBowtieVertex(b))
                return false;
            if (Mesh.IsBoundaryVertex(b) && p != Mesh.GetVertex(b))
                return false;
            return Mesh.IsBoundaryEdge(eid) || Mesh.IsBoundaryVertex(a) == false;
        }

        bool added_has_edge(int u, int v)
        {
            foreach (Index3i t in added)
                if ((t.a == u || t.b == u || t.c == u) && (t.a == v || t.b == v || t.c == v))
                    return true;
            return false;
        }

        // a bound on the distance of every point of the triangle (b, x, y) to what stays of its border: the segment b-x if keepX, b-y if keepY, always the
        // point b. The distance to a segment is convex, so over the triangle it is largest at a corner: at the one opposite the segment. With both
        // segments: a parallel to x-y meets the triangle in a segment no longer than x-y whose ends lie on b-x and b-y, so half of x-y is a bound, and
        // so is the distance of b to x-y: where b projects into x-y, the parallels to that altitude lead from every point to b-x or b-y within its length,
        // and where it does not, that distance is |b-x| or |b-y|, not less than the distance of that corner to the other segment (#3250)
        internal static double RemovedFoldDistance(Vector3d b, Vector3d x, Vector3d y, bool keepX, bool keepY)
        {
            double d = Math.Max(b.Distance(x), b.Distance(y));
            if (keepX)
                d = Math.Min(d, segment_distance(y, b, x));
            if (keepY)
                d = Math.Min(d, segment_distance(x, b, y));
            if (keepX && keepY)
                d = Math.Min(d, Math.Min(0.5 * x.Distance(y), segment_distance(b, x, y)));
            return d;
        }

        // (AllowZeroVolumePocketRemoval) merge the end a of the zero-length edge a-b into b; see the option
        bool try_merge_zero_length(int a, int b)
        {
            // (FixedHard holds vertex ids: a free b in the place of a fixed a could be moved by a later edit)
            if (hard_fixed(a) && hard_fixed(b) == false)
                return false;
            if (LockedEdges != null || RuleLockedEdges != null) {
                foreach (int x in Mesh.VtxVerticesItr(a))
                    if ((LockedEdges != null && LockedEdges.Contains(LockedKey(a, x))) || (RuleLockedEdges != null && RuleLockedEdges.Contains(LockedKey(a, x))))
                        return false;
            }
            begin_edit();
            var ta = new List<int>(Mesh.VtxTrianglesItr(a));
            var taSet = new HashSet<int>(ta);
            foreach (int t in ta) removed.Add(t);
            var candidates = new List<Index3i>();
            var candidateFrom = new List<int>();   // (index in removed: a renamed triangle is compared with itself; the sum of the star's normals says nothing on a thin sheet, #2904)
            for (int j = 0; j < ta.Count; ++j) {
                Index3i tv = Mesh.GetTriangle(ta[j]);
                var n = new Index3i(tv.a == a ? b : tv.a, tv.b == a ? b : tv.b, tv.c == a ? b : tv.c);
                if (n.a == n.b || n.b == n.c || n.c == n.a) continue;   // (the two triangles of the edge)
                candidates.Add(n);
                candidateFrom.Add(j);
            }
            // (a coincident pair: a candidate (b, x, y) and a triangle at b on the same three vertices; they share the edge x-y, found by its edge, so their
            // orientations are opposite whenever the mesh is a valid one; two candidates cannot share three vertices, they come from the distinct triangles of one star)
            var dead = new bool[candidates.Count];
            var existingDead = new HashSet<int>();
            for (int i = 0; i < candidates.Count; ++i) {
                Index3i n = candidates[i];
                int k = n.a == b ? 0 : n.b == b ? 1 : 2;
                int exy = Mesh.FindEdge(n[(k + 1) % 3], n[(k + 2) % 3]);
                if (exy < 0) continue;
                Index2i xt = Mesh.GetEdgeT(exy);
                foreach (int t in new[] { xt.a, xt.b }) {
                    if (t == DMesh3.InvalidID || taSet.Contains(t) || existingDead.Contains(t)) continue;
                    Index3i tv = Mesh.GetTriangle(t);
                    if (tv.a == b || tv.b == b || tv.c == b) { dead[i] = true; existingDead.Add(t); break; }
                }
            }
            // (the pair that goes with a removes the edges of its triangles at b too: b-x, b-y and x-y; a locked one stays, as every edit keeps them)
            if (LockedEdges != null || RuleLockedEdges != null) {
                foreach (int t in existingDead) {
                    Index3i tv = Mesh.GetTriangle(t);
                    for (int k = 0; k < 3; ++k) {
                        long key = LockedKey(tv[k], tv[(k + 1) % 3]);
                        if ((LockedEdges != null && LockedEdges.Contains(key)) || (RuleLockedEdges != null && RuleLockedEdges.Contains(key)))
                            return false;
                    }
                }
            }
            foreach (int t in existingDead) removed.Add(t);
            for (int i = 0; i < candidates.Count; ++i)
                if (dead[i] == false) { added.Add(candidates[i]); addedFrom.Add(candidateFrom[i]); }
            // (the edges x-y of the candidates keep their triangle on the other side with the same direction; only the edges b-x are new: the link check below covers them)
            // (nothing added: the star of b would vanish, with a closed component of its own at times: not a merge)
            if (added.Count == 0) return false;
            // the triangles at b after the edit must close one cycle around b (every b-x edge then has one triangle per direction; an input vertex on the rim or a bowtie, a direction used twice, or a merge that splits the link in two is refused)
            {
                var next = new Dictionary<int, int>();
                int links = 0;
                bool ok = true;
                void Link(Index3i t) {
                    int k = t.a == b ? 0 : t.b == b ? 1 : 2;
                    int u = t[(k + 1) % 3], v = t[(k + 2) % 3];
                    ++links;
                    if (next.ContainsKey(u)) ok = false; else next[u] = v;
                }
                foreach (int t in Mesh.VtxTrianglesItr(b))
                    if (taSet.Contains(t) == false && existingDead.Contains(t) == false) Link(Mesh.GetTriangle(t));
                // (nor may all of the other triangles at b go in pairs: then they are a closed fan of its own, a pillow that hangs on a, and the merge would delete it)
                if (links == 0 && existingDead.Count > 0) return false;
                foreach (Index3i t in added) Link(t);
                if (ok) {
                    int start = -1;
                    foreach (var kv in next) { start = kv.Key; break; }
                    int cur = start, steps = 0;
                    do {
                        if (next.TryGetValue(cur, out int nx) == false) { ok = false; break; }
                        cur = nx; ++steps;
                    } while (cur != start && steps <= links);
                    if (ok && steps != links) ok = false;
                }
                if (ok == false) return false;
            }
            // (no point moves, but what goes can leave its place uncovered: that distance is the edit's surface bound, #3250. Every triangle of a is the one it is
            // renamed to, at distance 0, but for two kinds. A pair: both are the same triangle of points, so the one at b stands for both. A triangle (a, b, x) of
            // the edge a-b: the segment b-x, covered by an added triangle with that edge, or in the bound of a pair with it; otherwise nothing of it need stay but b)
            double uncovered = 0;
            foreach (int t in existingDead) {
                Index3i tv = Mesh.GetTriangle(t);
                int k = tv.a == b ? 0 : tv.b == b ? 1 : 2;
                int x = tv[(k + 1) % 3], y = tv[(k + 2) % 3];
                uncovered = Math.Max(uncovered, RemovedFoldDistance(Mesh.GetVertex(b), Mesh.GetVertex(x), Mesh.GetVertex(y), added_has_edge(b, x), added_has_edge(b, y)));
            }
            foreach (int t in ta) {
                Index3i tv = Mesh.GetTriangle(t);
                if (tv.a != b && tv.b != b && tv.c != b) continue;
                int x = tv.a != a && tv.a != b ? tv.a : tv.b != a && tv.b != b ? tv.b : tv.c;
                bool inPair = false;
                foreach (int p in existingDead) {
                    Index3i pv = Mesh.GetTriangle(p);
                    if (pv.a == x || pv.b == x || pv.c == x) inPair = true;
                }
                if (inPair == false && added_has_edge(b, x) == false)
                    uncovered = Math.Max(uncovered, Mesh.GetVertex(b).Distance(Mesh.GetVertex(x)));
            }
            if (improves(0, uncovered, true) == false)
                return false;
            Vector3d pa = Mesh.GetVertex(a);
            var old = new List<Index3i>();
            var references = save_references(removed);
            foreach (int t in removed) { old.Add(Mesh.GetTriangle(t)); remove_triangle(t); }
            var tids = new List<int>();
            foreach (Index3i t in added) {
                int tid = Mesh.AppendTriangle(t.a, t.b, t.c);
                if (tid < 0) {
                    foreach (int u in tids) remove_triangle(u);
                    for (int j = 0; j < old.Count; ++j) {
                        int back = Mesh.AppendTriangle(old[j].a, old[j].b, old[j].c);
                        if (back >= 0) { mark_dirty(back); restore_reference(back, references[j]); }
                    }
                    return false;
                }
                tids.Add(tid);
                mark_dirty(tid);
            }
            if (Mesh.GetVtxEdgeCount(a) == 0) {
                if (atPosition != null) position_remove(a, pa);
                Mesh.RemoveVertex(a);
            }
            // (a vertex that lost all its triangles with the pair is not kept)
            foreach (Index3i t in old)
                for (int k = 0; k < 3; ++k)
                    if (t[k] != a && Mesh.IsVertex(t[k]) && Mesh.GetVtxEdgeCount(t[k]) == 0) {
                        if (atPosition != null) position_remove(t[k], Mesh.GetVertex(t[k]));
                        Mesh.RemoveVertex(t[k]);
                    }
            touched.Add(b);
            addedIds.AddRange(tids);
            commit_drift();
            ZeroLengthEdgesMerged++;
            return true;
        }

        // (AllowZeroVolumePocketRemoval) ta and tb share an edge and their third corners c, d are two vertices at exactly the same position: the
        // same triangle twice, once in each direction, a fold that encloses nothing (#2904: a fold on a seam, whose vertices are fixed, so that no
        // move or contraction opens it). Both are removed and c is merged into d, or d into c (a fixed one is kept first); no point moves. The
        // merge is the one of a zero-length edge, with its checks: the triangles around the kept vertex close one cycle, and improves
        bool try_remove_folded_pair(int ta, int tb)
        {
            if (stopped)
                return false;
            Index3i a = Mesh.GetTriangle(ta), b = Mesh.GetTriangle(tb);
            for (int k = 0; k < 3; ++k) {
                if (across(ta, a[k], a[(k + 1) % 3]) != tb)
                    continue;
                int c = a[(k + 2) % 3], d = IndexUtil.find_tri_other_vtx(a[k], a[(k + 1) % 3], b.array);
                if (d < 0 || c == d || Mesh.GetVertex(c) != Mesh.GetVertex(d))
                    continue;
                if (is_fixed(c) && is_fixed(d) == false) { int x = c; c = d; d = x; }
                return try_merge_zero_length(c, d) || try_merge_zero_length(d, c);
            }
            return false;
        }

        internal static bool IsZeroLengthContraction(Vector3d pa, Vector3d pb, Vector3d p) { return p == pb && pa == p; }

        // contract edge (a, b): b is kept, at position p
        [MethodImpl(JitHints.Optimize)]
        bool try_collapse(int a, int b, Vector3d p)
        {
            int eid = Mesh.FindEdge(a, b);
            // (the merge first; where it refuses, the plain contraction below gets its turn, so, edit by edit, the option does no worse than the default; the final counts are not guaranteed to be better)
            if (AllowZeroVolumePocketRemoval && eid >= 0 && stopped == false && IsZeroLengthContraction(Mesh.GetVertex(a), Mesh.GetVertex(b), p) && try_merge_zero_length(a, b))
                return true;
            if (stopped || eid < 0 || collapse_keeps_boundary(a, b, eid, p) == false)
                return false;
            if (FixedHard && (hard_fixed(a) || (hard_fixed(b) && p != Mesh.GetVertex(b))))
                return false;
            if (AllowedPositionF != null && p != Mesh.GetVertex(b) && AllowedPositionF(b, p) == false)
                return false;
            bool lockedEdge = has_locks && locked(a, b);
            if (lockedEdge && AllowLockedContraction == false)
                return false;
            // (a rule-locked edge at a moves with the contraction to b: it must be locked there as well, else it would be lost;
            // in the final stage of RuleLocksFollow a lock of RuleLockedEdges moves with it instead)
            if (LockedEdgeF != null || RuleLockedEdges != null) {
                foreach (int x in Mesh.VtxVerticesItr(a)) {
                    if (x == b || rule_locked(a, x) == false)
                        continue;
                    bool follows = followRuleLocks && RuleLockedEdges.Contains(LockedKey(a, x)) && (LockedEdgeF == null || LockedEdgeF(a, x) == false);
                    if (follows == false && rule_locked(b, x) == false && (LockedEdges == null || LockedEdges.Contains(LockedKey(b, x)) == false))
                        return false;
                }
            }
            bool setLocked = LockedEdges != null && LockedEdges.Contains(LockedKey(a, b));
            begin_edit();
            foreach (int t in Mesh.VtxTrianglesItr(a)) {
                removed.Add(t);
                Index3i tv = Mesh.GetTriangle(t);
                if (tv.a == b || tv.b == b || tv.c == b)
                    continue;
                added.Add(new Index3i(tv.a == a ? b : tv.a, tv.b == a ? b : tv.b, tv.c == a ? b : tv.c));
                addedFrom.Add(removed.Count - 1);
            }
            if (p != Mesh.GetVertex(b)) {
                foreach (int t in Mesh.VtxTrianglesItr(b)) {
                    Index3i tv = Mesh.GetTriangle(t);
                    if (tv.a == a || tv.b == a || tv.c == a)
                        continue;
                    removed.Add(t);
                    added.Add(tv);
                    addedFrom.Add(removed.Count - 1);
                }
            }
            movedV = b; movedPos = p; vanishing = a;
            bool ok = improves(Math.Max(p.Distance(Mesh.GetVertex(a)), p.Distance(Mesh.GetVertex(b))));
            movedV = -1;
            if (ok == false)
                return false;
            Vector3d pa = Mesh.GetVertex(a);
            DMesh3.EdgeCollapseInfo info;
            // (the triangles of a: removed or moved to b)
            foreach (int t in Mesh.VtxTrianglesItr(a))
                pairsStale.Add(t);
            // (the locks at a move to b; a locked edge that is contracted is gone)
            List<int> lockedAtA = null;
            if (LockedEdges != null && LockedEdges.Count > 0) {
                foreach (int x in Mesh.VtxVerticesItr(a))
                    if (x != b && LockedEdges.Contains(LockedKey(a, x))) (lockedAtA ?? (lockedAtA = new List<int>())).Add(x);
            }
            List<int> ruleLockedAtA = null;
            if (followRuleLocks) {
                foreach (int x in Mesh.VtxVerticesItr(a))
                    if (x != b && RuleLockedEdges.Contains(LockedKey(a, x))) (ruleLockedAtA ?? (ruleLockedAtA = new List<int>())).Add(x);
            }
            if (Mesh.CollapseEdge(b, a, out info) != MeshResult.Ok)
                return false;
            if (ruleLockedAtA != null) {
                if (RuleLockedEdges.Contains(LockedKey(a, b)) == false) {
                    if (FixedVertexF != null && FixedVertexF(b)) RuleLocksReroutedThroughFixed++;
                    else RuleLocksReroutedThroughOther++;
                }
                foreach (int x in ruleLockedAtA) {
                    RuleLockedEdges.Remove(LockedKey(a, x));
                    RuleLockedEdges.Add(LockedKey(b, x));
                }
            }
            if (lockedAtA != null) {
                foreach (int x in lockedAtA) {
                    LockedEdges.Remove(LockedKey(a, x));
                    LockedEdges.Add(LockedKey(b, x));
                }
            }
            if (lockedEdge) {
                LockedEdges?.Remove(LockedKey(a, b));
                if (followRuleLocks) RuleLockedEdges.Remove(LockedKey(a, b));
                if (setLocked) LockedContractions++;
                else RuleLockedContractions++;
            }
            if (atPosition != null)
                position_remove(a, pa);
            set_vertex(b, p);
            foreach (int t in Mesh.VtxTrianglesItr(b))
                mark_dirty(t);
            touched.Add(b);
            commit_drift();
            Collapses++;
            if (lastAcceptWasNeutral)
                NeutralContractions++;
            return true;
        }

        // (AllowZeroAreaLockedFlips) the flip of edge a-b of the triangles (a, b, c) and (b, a, d): one of them has exactly zero area with a-b its longest edge,
        // and the two new triangles (c, d, b) and (d, c, a) both have a positive area: the covered set is the same
        bool zero_area_long_edge_flip(int a, int b, int c, int d)
        {
            return ZeroAreaLongEdgeFlip(Mesh.GetVertex(a), Mesh.GetVertex(b), Mesh.GetVertex(c), Mesh.GetVertex(d));
        }

        internal static bool ZeroAreaLongEdgeFlip(Vector3d pa, Vector3d pb, Vector3d pc, Vector3d pd)
        {
            // (exact: IsDegenerate decides collinearity with exact predicates, as is_bad does)
            Triangle3d t0 = new Triangle3d(pa, pb, pc), t1 = new Triangle3d(pb, pa, pd);
            bool z0 = ExactTriangleIntersection.IsDegenerate(ref t0), z1 = ExactTriangleIntersection.IsDegenerate(ref t1);
            if (z0 == z1)
                return false;   // (both zero: no flip makes positive areas; none zero: not a sliver flip)
            // the apex of the zero-area triangle lies on a-b: collinear (exact) and inside the box of a-b, then on the segment, so a-b is the longest edge
            Vector3d x = z0 ? pc : pd;
            if (x.x < Math.Min(pa.x, pb.x) || x.x > Math.Max(pa.x, pb.x) || x.y < Math.Min(pa.y, pb.y) || x.y > Math.Max(pa.y, pb.y) || x.z < Math.Min(pa.z, pb.z) || x.z > Math.Max(pa.z, pb.z))
                return false;
            Triangle3d n0 = new Triangle3d(pc, pd, pb), n1 = new Triangle3d(pd, pc, pa);
            return ExactTriangleIntersection.IsDegenerate(ref n0) == false && ExactTriangleIntersection.IsDegenerate(ref n1) == false;
        }

        bool try_flip(int eid)
        {
            if (stopped || Mesh.IsEdge(eid) == false || Mesh.IsBoundaryEdge(eid))
                return false;
            // as DMesh3.FlipEdge: edge a -> b in t0 = (a, b, c), t1 has d; afterwards t0 = (c, d, b), t1 = (d, c, a)
            Index2i ev = Mesh.GetEdgeV(eid), et = Mesh.GetEdgeT(eid);
            int a = ev.a, b = ev.b;
            int[] t0v = Mesh.GetTriangle(et.a).array, t1v = Mesh.GetTriangle(et.b).array;
            int c = IndexUtil.orient_tri_edge_and_find_other_vtx(ref a, ref b, t0v);
            int d = IndexUtil.find_tri_other_vtx(a, b, t1v);
            if (c < 0 || d < 0 || Mesh.FindEdge(c, d) >= 0)
                return false;
            bool degenerateFlip = false;
            if (has_locks && locked(a, b)) {
                if (AllowZeroAreaLockedFlips == false || (LockedEdges != null && LockedEdges.Contains(LockedKey(a, b))) || (RuleLockedEdges != null && RuleLockedEdges.Contains(LockedKey(a, b))) || zero_area_long_edge_flip(a, b, c, d) == false)
                    return false;
                degenerateFlip = true;
            }
            begin_edit();
            removed.Add(et.a); removed.Add(et.b);
            added.Add(new Index3i(c, d, b)); addedFrom.Add(-1);
            added.Add(new Index3i(d, c, a)); addedFrom.Add(-1);
            // how far the surface moves, the smallest of three bounds. (1) Let p on a-b and q on c-d be their nearest
            // points; with c and d moved by p - q, the segment c-d meets a-b at p (on both closed segments), so the
            // four points lie in one plane and both pairs of triangles cover the same convex quad (or triangle): twice
            // the distance of the segments. (2) A point of (c, d, b) or (d, c, a) with c replaced by its nearest point
            // in (a, b, d) lies in it: the new triangles are within the distance of c to (a, b, d) of the old ones; the
            // old ones within the distance of a to (c, d, b) or of b to (d, c, a) of the new ones, by the same
            // argument. (3) A convex quad in one plane (exact: coplanar, the diagonals cross properly): the same set, 0
            Vector3d pa = pos(a), pb = pos(b), pc = pos(c), pd = pos(d);
            double crossing = 2 * segments_distance(pa, pb, pc, pd);
            double general = Math.Max(Math.Min(triangle_distance_bound(pc, pa, pb, pd), triangle_distance_bound(pd, pa, pb, pc)),
                Math.Min(triangle_distance_bound(pa, pc, pd, pb), triangle_distance_bound(pb, pd, pc, pa)));
            double surface = Math.Min(crossing, general);
            if (surface > 0 && flat_convex(pa, pb, pc, pd))
                surface = 0;
            if (improves(0, surface, true) == false)
                return false;
            DMesh3.EdgeFlipInfo info;
            if (Mesh.FlipEdge(eid, out info) != MeshResult.Ok)
                return false;
            mark_dirty(et.a); mark_dirty(et.b);
            touched.Add(a); touched.Add(b);
            // (FlipEdge keeps the two ids: t0 = (c, d, b), t1 = (d, c, a))
            addedIds.Add(et.a); addedIds.Add(et.b);
            commit_drift();
            Flips++;
            if (degenerateFlip) ZeroAreaLockedFlips++;
            return true;
        }

        // the triangle across edge (u, v) from t, or -1
        int across(int t, int u, int v)
        {
            int eid = Mesh.FindEdge(u, v);
            if (eid < 0) return -1;
            Index2i et = Mesh.GetEdgeT(eid);
            return (et.a == t) ? et.b : (et.b == t) ? et.a : -1;
        }

        // two caps on both sides of edge (a, b), T = (a, b, c) and U = (b, a, d), whose apexes lie between a and b
        // (a flip gives two caps again): T and U removed, and the edges of their neighbours that run along
        // the segment split at the other apex, so that the two sides are zipped together. With the order a, c,
        // d, b along the edge: N1 = (c, b, x) across (b, c) becomes (c, d, x), (d, b, x); N2 = (d, a, y) across
        // (a, d) becomes (d, c, y), (c, a, y).
        [MethodImpl(JitHints.Optimize)]
        bool try_zip(int eid)
        {
            if (stopped || Mesh.IsEdge(eid) == false || Mesh.IsBoundaryEdge(eid))
                return false;
            Index2i ev = Mesh.GetEdgeV(eid), et = Mesh.GetEdgeT(eid);
            int a = ev.a, b = ev.b;
            int tT = et.a, tU = et.b;
            int c = IndexUtil.orient_tri_edge_and_find_other_vtx(ref a, ref b, Mesh.GetTriangle(tT).array);
            int d = IndexUtil.find_tri_other_vtx(a, b, Mesh.GetTriangle(tU).array);
            if (c < 0 || d < 0 || c == d || Mesh.FindEdge(c, d) >= 0)
                return false;
            if (has_locks && (triangle_locked(tT) || triangle_locked(tU)))
                return false;
            Vector3d pa = pos(a), ab = pos(b) - pa;
            double sc = (pos(c) - pa).Dot(ab) / ab.LengthSquared, sd = (pos(d) - pa).Dot(ab) / ab.LengthSquared;
            if (!(sc > 0 && sc < 1 && sd > 0 && sd < 1) || sc == sd)
                return false;
            int n1, n2, x, y;
            begin_edit();
            removed.Add(tT); removed.Add(tU);
            if (sc < sd) {
                n1 = across(tT, b, c); n2 = across(tU, a, d);
                if (n1 < 0 || n2 < 0) return false;
                x = IndexUtil.find_tri_other_vtx(b, c, Mesh.GetTriangle(n1).array);
                y = IndexUtil.find_tri_other_vtx(a, d, Mesh.GetTriangle(n2).array);
                added.Add(new Index3i(c, d, x)); added.Add(new Index3i(d, b, x));
                added.Add(new Index3i(d, c, y)); added.Add(new Index3i(c, a, y));
            } else {
                // order a, d, c, b: N1 = (a, c, x) across (c, a) becomes (a, d, x), (d, c, x); N2 = (b, d, y) across
                // (d, b) becomes (b, c, y), (c, d, y)
                n1 = across(tT, c, a); n2 = across(tU, d, b);
                if (n1 < 0 || n2 < 0) return false;
                x = IndexUtil.find_tri_other_vtx(c, a, Mesh.GetTriangle(n1).array);
                y = IndexUtil.find_tri_other_vtx(d, b, Mesh.GetTriangle(n2).array);
                added.Add(new Index3i(a, d, x)); added.Add(new Index3i(d, c, x));
                added.Add(new Index3i(b, c, y)); added.Add(new Index3i(c, d, y));
            }
            if (n1 == n2 || n1 == tU || n2 == tT || x < 0 || y < 0 || x == d || y == c || x == y)
                return false;
            removed.Add(n1); removed.Add(n2);
            for (int k = 0; k < 4; ++k)
                addedFrom.Add(k < 2 ? 2 : 3);
            // (the new edges must not exist yet: (d, x), (c, y))
            if (Mesh.FindEdge(d, x) >= 0 || Mesh.FindEdge(c, y) >= 0)
                return false;
            // how far the surface moves: with c and d moved onto the segment a-b, the old and the new triangles cover
            // the same set, so at most twice the larger distance of c, d to the segment
            double surface = 2 * Math.Max(segment_distance(pos(c), pa, pos(b)), segment_distance(pos(d), pa, pos(b)));
            if (improves(0, surface, true) == false)
                return false;
            var old = new List<Index3i>();
            var references = save_references(removed);
            foreach (int t in removed) {
                old.Add(Mesh.GetTriangle(t));
                remove_triangle(t);
            }
            var tids = new List<int>();
            foreach (Index3i t in added) {
                int tid = Mesh.AppendTriangle(t.a, t.b, t.c);
                if (tid < 0) {
                    // (not expected: the checks above keep the mesh manifold) undone, the old triangles with their
                    // references
                    foreach (int u in tids)
                        remove_triangle(u);
                    for (int j = 0; j < old.Count; ++j) {
                        int back = Mesh.AppendTriangle(old[j].a, old[j].b, old[j].c);
                        mark_dirty(back);
                        if (back >= 0)
                            restore_reference(back, references[j]);
                    }
                    return false;
                }
                tids.Add(tid);
                mark_dirty(tid);
            }
            touched.Add(c); touched.Add(d);
            addedIds.AddRange(tids);
            commit_drift();
            Zips++;
            return true;
        }

        // a strip: the degenerate triangles and slivers (below OrientedArea times the degenerate area) connected to t0
        // across edges (at most MaxStripTriangles; or a part of them, see below), a disk whose
        // boundary is one simple loop, all of its vertices between the two loop vertices farthest apart (e0, e1) along
        // the segment between them, and the loop strictly monotone along it on both sides (the two chains from e0 to
        // e1). A flip gives slivers again, as for the zip of two caps, which this generalizes: the strip is removed and
        // the triangles outside it along both chains are split at the vertices of the other chain, so that both sides
        // share one chain, the vertices of both in their order along the segment; the strip's inner vertices are
        // removed. Each outer triangle (r, p, x) across the loop edge (p, r) becomes (s1, p, x), (s2, s1, x), ...,
        // (r, sm, x), with s1..sm the merged chain's vertices between p and r.
        [MethodImpl(JitHints.Optimize)]
        bool try_strip(int t0)
        {
            // first along the line of t0's longest edge (its vertices within maxLength / 2 of it: a strip that branches
            // is no disk with a monotone boundary, its branches are), then in all directions
            Index3i tv = Mesh.GetTriangle(t0);
            int kl = 0;
            for (int k = 1; k < 3; ++k)
                if (pos(tv[k]).DistanceSquared(pos(tv[(k + 1) % 3])) > pos(tv[kl]).DistanceSquared(pos(tv[(kl + 1) % 3])))
                    kl = k;
            Vector3d l0 = pos(tv[kl]), l1 = pos(tv[(kl + 1) % 3]);
            // (every proposal counts, also those that fail before they are evaluated: at most MaxStripProposals per
            // degenerate triangle, so the cost stays linear in MaxStripTriangles)
            int tried = 0;
            if (EvaluationLimitReached)
                return false;
            foreach (bool alongLine in new[] { true, false }) {
                List<int> strip = strip_around(t0, alongLine ? l0 : Vector3d.Zero, alongLine ? l1 : Vector3d.Zero, alongLine);
                if (strip == null)
                    return false;
                // the largest part of it (in breadth first order) that can be zipped
                for (int m = strip.Count; m >= 2 && tried < MaxStripProposals; --m) {
                    tried++;
                    if (zip_strip(strip.GetRange(0, m), out bool undone))
                        return true;
                    // (an undone edit gives the restored triangles new ids: the strip's ids are stale)
                    if (undone || EvaluationLimitReached)
                        return false;
                }
            }
            return false;
        }

        // the degenerate triangles and slivers connected to t0 across edges, breadth first (at most MaxStripTriangles;
        // alongLine: only those with their vertices within maxLength / 2 of the line through l0 and l1); null if one is
        // at the boundary
        [MethodImpl(JitHints.Optimize)]
        List<int> strip_around(int t0, Vector3d l0, Vector3d l1, bool alongLine)
        {
            // (the direction not normalized: Normalized has an absolute threshold, which would depend on the scale)
            Vector3d dir = l1 - l0;
            double len2 = dir.LengthSquared;
            Index3i t0v = Mesh.GetTriangle(t0);
            double half = 0.5 * maxLength_of(t0v.a), eps = areaEps_of(t0v.a);
            Func<int, bool> near = (v) => {
                Vector3d d = pos(v) - l0;
                return len2 > 0 && (d - (d.Dot(dir) / len2) * dir).Length <= half;
            };
            var strip = new List<int> { t0 };
            var inStrip = new HashSet<int> { t0 };
            for (int i = 0; i < strip.Count && strip.Count < MaxStripTriangles; ++i) {
                Index3i te = Mesh.GetTriEdges(strip[i]);
                for (int k = 0; k < 3 && strip.Count < MaxStripTriangles; ++k) {
                    Index2i et = Mesh.GetEdgeT(te[k]);
                    if (et.b == DMesh3.InvalidID)
                        return null;
                    int nb = (et.a == strip[i]) ? et.b : et.a;
                    // (slivers just above the degenerate area too: a flip of a cap onto one gives a degenerate triangle)
                    if (inStrip.Contains(nb) || (area(nb) >= OrientedArea * eps && is_bad(nb) == false))
                        continue;
                    if (alongLine) {
                        Index3i nv = Mesh.GetTriangle(nb);
                        if (near(nv.a) == false || near(nv.b) == false || near(nv.c) == false)
                            continue;
                    }
                    strip.Add(nb); inStrip.Add(nb);
                }
            }
            return strip;
        }

        // zip the strip (see try_strip) if it is a disk with a monotone boundary and the edit improves
        [MethodImpl(JitHints.Optimize)]
        bool zip_strip(List<int> strip, out bool undone)
        {
            undone = false;
            // (a strip zip removes vertices and edges of its triangles: not where one is fixed hard or locked)
            if (FixedHard || has_locks) {
                foreach (int t in strip) {
                    Index3i stv = Mesh.GetTriangle(t);
                    if (triangle_locked(t) || hard_fixed(stv.a) || hard_fixed(stv.b) || hard_fixed(stv.c))
                        return false;
                }
            }
            var inStrip = new HashSet<int>(strip);
            // its boundary: the directed edges of the strip's triangles whose other side is outside it
            var next = new Dictionary<int, int>();
            var outer = new Dictionary<int, int>();     // the triangle across the loop edge from v to next[v]
            var verts = new HashSet<int>();
            int innerSides = 0;
            foreach (int t in strip) {
                Index3i tv = Mesh.GetTriangle(t);
                for (int k = 0; k < 3; ++k) {
                    int u = tv[k], v = tv[(k + 1) % 3];
                    verts.Add(u);
                    int nb = across(t, u, v);
                    if (nb < 0)
                        return false;
                    if (inStrip.Contains(nb)) {
                        innerSides++;
                        continue;
                    }
                    if (next.ContainsKey(u))
                        return false;   // (the boundary passes u twice)
                    next[u] = v;
                    outer[u] = nb;
                }
            }
            // a disk: one loop through all boundary vertices, and Euler characteristic 1
            int n = next.Count, start = int.MaxValue, steps = 0;
            foreach (int v in next.Keys)
                start = Math.Min(start, v);
            for (int v = start; ; ) {
                int nv;
                if (next.TryGetValue(v, out nv) == false || ++steps > n)
                    return false;
                v = nv;
                if (v == start)
                    break;
            }
            if (steps != n || verts.Count - (innerSides / 2 + n) + strip.Count != 1)
                return false;
            var loop = new List<int>(n);
            for (int v = start; loop.Count < n; v = next[v])
                loop.Add(v);
            // the ends: the loop vertices farthest apart
            int i0 = 0, i1 = 0;
            double far = -1;
            for (int i = 0; i < n; ++i)
                for (int j = i + 1; j < n; ++j) {
                    double dd = pos(loop[i]).DistanceSquared(pos(loop[j]));
                    if (dd > far) { far = dd; i0 = i; i1 = j; }
                }
            Vector3d e0 = pos(loop[i0]), dir = pos(loop[i1]) - e0;
            double len2 = dir.LengthSquared;
            if (!(len2 > 0))
                return false;
            var param = new Dictionary<int, double>();
            // every vertex between the ends along the segment; w: the largest distance to the line through them
            double w = 0;
            // (relative to e0, which is exact for nearby points: e0 + s dir would carry the rounding error of the
            // coordinates' size into w)
            foreach (int v in verts) {
                Vector3d dv = pos(v) - e0;
                double s = dv.Dot(dir) / len2;
                if (!(s >= 0 && s <= 1))
                    return false;
                param[v] = s;
                w = Math.Max(w, (dv - s * dir).Length);
            }
            // both chains strictly monotone: from e0 to e1 along the loop, and against it
            var chainA = new List<int>();
            for (int i = i0; ; i = (i + 1) % n) {
                chainA.Add(loop[i]);
                if (i == i1) break;
            }
            var chainB = new List<int>();
            for (int i = i0; ; i = (i + n - 1) % n) {
                chainB.Add(loop[i]);
                if (i == i1) break;
            }
            for (int i = 1; i < chainA.Count; ++i)
                if (!(param[chainA[i]] > param[chainA[i - 1]]))
                    return false;
            for (int i = 1; i < chainB.Count; ++i)
                if (!(param[chainB[i]] > param[chainB[i - 1]]))
                    return false;
            // the merged chain, in the order along the segment (ties by id, so that it is deterministic)
            var merged = new List<int>(chainA);
            merged.AddRange(chainB.GetRange(1, chainB.Count - 2));
            merged.Sort((x, y) => { int c = param[x].CompareTo(param[y]); return c != 0 ? c : x.CompareTo(y); });
            var rank = new Dictionary<int, int>();
            for (int i = 0; i < merged.Count; ++i)
                rank[merged[i]] = i;
            // the edit: the strip and the split outer triangles removed, those outer triangles split along the merged
            // chain. An outer triangle with |rank[r] - rank[p]| == 1 is not split at all; leaving it untouched avoids
            // stamping the strip's editDrift onto it (#2355). Proof of Hausdorff(R, A) <= 2 w and (J1)-(J3):
            // docs/internal/design/SAFE_ROUNDING_D1_DRIFT.md section 3.6.
            begin_edit();
            removed.AddRange(strip);
            var outerSet = new HashSet<int>();
            foreach (int p in loop) {
                int r = next[p], o = outer[p];
                int x = IndexUtil.find_tri_other_vtx(p, r, Mesh.GetTriangle(o).array);
                if (x < 0 || verts.Contains(x) || outerSet.Add(o) == false)
                    return false;
                int ip = rank[p], ir = rank[r], step = (ir > ip) ? 1 : -1;
                if (ir == ip + step)
                    continue;
                removed.Add(o);
                int from = removed.Count - 1;
                for (int i = ip; i != ir; i += step) {
                    added.Add(new Index3i(merged[i + step], merged[i], x));
                    addedFrom.Add(from);
                }
            }
            // manifold afterwards: every directed edge of the added triangles once, on an edge that no kept triangle
            // runs through in the same direction and at most one kept triangle uses
            var removedSet = new HashSet<int>(removed);
            var directed = new HashSet<Index2i>();
            foreach (Index3i t in added)
                for (int k = 0; k < 3; ++k) {
                    int u = t[k], v = t[(k + 1) % 3];
                    if (directed.Add(new Index2i(u, v)) == false)
                        return false;
                    int eid = Mesh.FindEdge(u, v);
                    if (eid < 0)
                        continue;
                    Index2i et = Mesh.GetEdgeT(eid);
                    int kept = 0;
                    foreach (int kt in new[] { et.a, et.b }) {
                        if (kt == DMesh3.InvalidID || removedSet.Contains(kt))
                            continue;
                        kept++;
                        if (runs(Mesh.GetTriangle(kt), u, v))
                            return false;
                    }
                    if (kept > 1)
                        return false;
                }
            // how far the surface moves: with every vertex of the strip moved onto the line through e0 and e1 (by at
            // most w, in their order along it), the strip is a segment covered by the merged chain, and each outer
            // triangle and its split cover the same set; so do the old and the new triangles: at most 2 w
            if (improves(0, 2 * w, true) == false)
                return false;
            // (the split triangles keep the group of the outer triangle they replace)
            var old = new List<Index3i>();
            var groups = new List<int>();
            var references = save_references(removed);
            foreach (int t in removed) {
                old.Add(Mesh.GetTriangle(t));
                groups.Add(Mesh.HasTriangleGroups ? Mesh.GetTriangleGroup(t) : -1);
                remove_triangle(t);
            }
            var tids = new List<int>();
            for (int i = 0; i < added.Count; ++i) {
                Index3i t = added[i];
                int tid = Mesh.AppendTriangle(t.a, t.b, t.c, groups[addedFrom[i]]);
                if (tid < 0) {
                    // (not expected: the checks above keep the mesh manifold) undone
                    foreach (int u in tids)
                        remove_triangle(u);
                    for (int j = 0; j < old.Count; ++j) {
                        int back = Mesh.AppendTriangle(old[j].a, old[j].b, old[j].c, groups[j]);
                        if (back >= 0) {
                            mark_dirty(back);
                            restore_reference(back, references[j]);
                        }
                    }
                    undone = true;
                    return false;
                }
                tids.Add(tid);
                mark_dirty(tid);
            }
            // the strip's inner vertices are left without triangles
            foreach (int v in verts)
                if (rank.ContainsKey(v) == false && Mesh.IsVertex(v) && Mesh.GetVtxEdgeCount(v) == 0) {
                    if (atPosition != null)
                        position_remove(v, Mesh.GetVertex(v));
                    Mesh.RemoveVertex(v, false, false);
                }
            foreach (int v in verts)
                touched.Add(v);
            addedIds.AddRange(tids);
            commit_drift();
            Zips++;
            StripZips++;
            return true;
        }

        // v / |v|, or 0 if v is 0 or not finite, computed as Vector3d.Normalize does (times 1 / |v|, so the bits are the
        // same where that one is above its threshold) but without the threshold: Normalized returns 0 below the absolute
        // MathUtil.Epsilon, which made the edits depend on the scale. Components below 1e-150 or above 1e150, whose
        // squares would underflow or overflow, are first scaled by an exact power of two. So 2^k v gives the same unit
        // vector as v, bit for bit
        internal static Vector3d unit(Vector3d v)
        {
            double m = Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
            if (!(m > 0 && m < double.PositiveInfinity))
                return Vector3d.Zero;
            if (m < 1e-150)
                v *= 4.149515568880993E+180;        // 2^600
            else if (m > 1e150)
                v *= 2.409919865102884E-181;        // 2^-600
            double l = v.Length;
            double inv = 1.0 / l;
            return new Vector3d(v.x * inv, v.y * inv, v.z * inv);
        }

        // the unit normal of a triangle as DMesh3.GetTriNormal computes it (MathUtil.Normal: the unit edges a-b and b-c,
        // their cross product made unit), with unit() instead of Normalize: the same bits where both are longer than
        // MathUtil.Epsilon, and no threshold below it
        Vector3d tri_normal(int tid)
        {
            Index3i t = Mesh.GetTriangle(tid);
            Vector3d a = Mesh.GetVertex(t.a), b = Mesh.GetVertex(t.b), c = Mesh.GetVertex(t.c);
            return unit(unit(b - a).Cross(unit(c - b)));
        }

        // the unit in the last place of x >= 0 (a power of two; the smallest subnormal for 0 and subnormals; NaN if not
        // finite)
        static double ulp(double x)
        {
            if (!(x < double.PositiveInfinity))
                return double.NaN;
            long bits = BitConverter.DoubleToInt64Bits(x);
            int e = (int)((bits >> 52) & 0x7FF);
            // (2^(e - 1075): a normal number for e > 52, else the subnormal with that one bit)
            return e > 52 ? BitConverter.Int64BitsToDouble((long)(e - 52) << 52)
                : e > 0 ? BitConverter.Int64BitsToDouble(1L << (e - 1)) : double.Epsilon;
        }

        // the positions with vertices of different exact points (PointIdF), each as its vertices in id order; in order
        // of their smallest vertex id (deterministic)
        List<List<int>> false_contacts()
        {
            var groups = new List<List<int>>();
            foreach (List<int> list in atPosition.Values) {
                if (list.Count < 2)
                    continue;
                int first = -1;
                bool differ = false;
                foreach (int v in list) {
                    int id = PointIdF(v);
                    if (id < 0) continue;
                    if (first < 0) first = id;
                    else if (id != first) differ = true;
                }
                if (differ) {
                    var g = new List<int>(list);
                    g.Sort();
                    groups.Add(g);
                }
            }
            groups.Sort((x, y) => x[0].CompareTo(y[0]));
            return groups;
        }

        // the vertices of the contact g that may be moved off it, in the order they are tried
        List<int> contact_vertices(List<int> g)
        {
            // the exact point with the most vertices here stays (where the solid touches itself, its vertices
            // must keep sharing the position; ties: the point of the smallest vertex); of the others only a
            // point with a single vertex here is moved, so no contact of one exact point is broken up (a point
            // with several vertices here stays, and the position is counted as left)
            var count = new Dictionary<int, int>();
            foreach (int v in g) {
                int c;
                count.TryGetValue(PointIdF(v), out c);
                count[PointIdF(v)] = c + 1;
            }
            int keep = PointIdF(g[0]);
            foreach (int v in g)
                if (count[PointIdF(v)] > count[keep]) keep = PointIdF(v);
            var movable = new List<int>();
            foreach (int v in g)
                if (PointIdF(v) != keep && count[PointIdF(v)] == 1) movable.Add(v);
            var order = new List<int>();
            foreach (int v in movable) if (FixedVertexF == null || FixedVertexF(v) == false) order.Add(v);
            foreach (int v in movable) if (FixedVertexF != null && FixedVertexF(v)) order.Add(v);
            return order;
        }

        // separate the contacts the rounding made: move one vertex of a contact off its position, towards the centroid
        // of its neighbours or along its normal (both ways), from a few units in the last place up to maxLength; a move
        // is applied if it adds neither an intersection nor a degenerate triangle (improves, as every edit), so the
        // vertex then meets the other sheet nowhere. Vertices that are not fixed first; a fixed vertex (FixedVertexF,
        // eg an input point) is moved only as a fallback, where no vertex of the contact that is not fixed could be
        // moved (its double is then no longer its exact point, by a few units in the last place: a contact counts as a
        // defect, a moved input point does not). Returns the moves applied
        int separate_false_contacts()
        {
            int moved = 0;
            // a vertex whose moves all failed is not tried again (a later move elsewhere rarely frees it, and each try
            // costs up to three directions per step)
            var failed = new HashSet<int>();
            for (bool again = true; again && EvaluationLimitReached == false; ) {
                again = false;
                foreach (List<int> g in false_contacts()) {
                    List<int> order = contact_vertices(g);
                    if (diag != null) diag_begin_contact(Mesh.GetVertex(g[0]));
                    foreach (int v in order) {
                        if (failed.Contains(v) || Mesh.IsVertex(v) == false || Mesh.IsBoundaryVertex(v) || Mesh.GetVtxEdgeCount(v) == 0)
                            continue;
                        if (try_separate(v)) {
                            moved++;
                            again = true;
                            break;
                        }
                        failed.Add(v);
                    }
                    if (diag != null) diag_end();
                }
            }
            return moved;
        }

        bool try_separate(int v)
        {
            Vector3d c = Mesh.GetVertex(v), ctr = Vector3d.Zero, n = Vector3d.Zero;
            int k = 0;
            foreach (int u in Mesh.VtxVerticesItr(v)) { ctr += Mesh.GetVertex(u); k++; }
            foreach (int t in Mesh.VtxTrianglesItr(v)) {
                Index3i tv = Mesh.GetTriangle(t);
                Vector3d a = Mesh.GetVertex(tv.a);
                n += (Mesh.GetVertex(tv.b) - a).Cross(Mesh.GetVertex(tv.c) - a);
            }
            var dirs = new List<Vector3d>();
            if (k > 0) dirs.Add(unit(ctr / k - c));
            dirs.Add(unit(n));
            dirs.Add(-unit(n));
            double largest = Math.Max(Math.Abs(c.x), Math.Max(Math.Abs(c.y), Math.Abs(c.z)));
            // the first step: a few units in the last place of the position; at the origin (no such unit) the unit of
            // the bound of v's component, as in fix_intersection (so the steps do not start in the subnormals)
            double bound = maxLength_of(v);
            double s0 = largest > 0 ? 4 * ulp(largest) : ulp(bound);
            if (!(s0 > 0 && s0 < double.PositiveInfinity))
                return false;
            for (double s = s0; s <= bound; s *= 4)
                foreach (Vector3d d in dirs) {
                    if (d == Vector3d.Zero)
                        continue;
                    if (try_move(v, c + s * d, removesContact: true))
                        return true;
                    if (EvaluationLimitReached)
                        return false;
                }
            return false;
        }

        // the contact pass (see Apply): per group of vertices at one position (in the order of their smallest id), the
        // first vertex of valence 3 whose removal improves; repeated while it removes some (at most once per vertex)
        [MethodImpl(JitHints.Optimize)]
        int remove_contact_vertices()
        {
            int removedNow = 0;
            for (bool again = true; again; ) {
                again = false;
                var groups = new List<List<int>>();
                foreach (List<int> list in atPosition.Values)
                    if (list.Count > 1) {
                        var g = new List<int>(list);
                        g.Sort();
                        groups.Add(g);
                    }
                groups.Sort((x, y) => x[0].CompareTo(y[0]));
                foreach (List<int> g in groups)
                    foreach (int u in g)
                        if (Mesh.IsVertex(u) && coarse_at(u) && try_remove_vertex(u)) {
                            removedNow++;
                            again = true;
                            break;
                        }
            }
            return removedNow;
        }

        // (for tests) the repair without remove_degenerate_corners
        [ThreadStatic] internal static bool NoCornerRemovalOnThisThread;

        // The last resort for degenerate triangles: their corners of valence 3 are removed, then the passes run again. With evaluations of its own
        // (and pair tests, where the stages before it left fewer than a quarter of the budget of a part): the joint stage before it may use up the repair's without reaching the limit, and that is what EvaluationLimitReached is about, so it does not change here
        // (CornerStageStopped says that this budget was used up)
        void corner_stage(ref List<Index2i> pairs, ref List<int> bad)
        {
            // (a repair at its effort limit is over)
            if (EvaluationLimitReached)
                return;
            long evaluationsBefore = maxEvaluations, pairsBefore = pairBudget;
            maxEvaluations = evaluations + (10000 + (long)MaxEvaluationsPerDefect * (bad.Count + pairs.Count)) / CornerEffortDivisor;
            pairBudget = Math.Max(pairBudget, pairTests + part_pair_budget(pairs, bad) / 4 / CornerEffortDivisor);
            if (remove_degenerate_corners(bad) > 0) {
                bad = degenerate_triangles();
                pairs = intersecting_pairs();
                repair_passes(ref pairs, ref bad);
            }
            maxEvaluations = evaluationsBefore;
            pairBudget = pairsBefore;
            CornerStageStopped = EvaluationLimitReached;
            EvaluationLimitReached = StoppedByPairTests = false;
        }
        // (for tests) divides the evaluations of corner_stage; whether the last Apply used it up
        internal int CornerEffortDivisor = 1;
        internal bool CornerStageStopped;

        // removes corners of valence 3 of the degenerate triangles, also where that leaves as many defects (three triangles become one that is
        // still degenerate, whose own corners can then go), again until none is left. Returns how many
        int remove_degenerate_corners(List<int> bad)
        {
            int removedNow = 0;
            var work = new List<int>(bad);
            for (bool again = true; again; ) {
                again = false;
                for (int i = 0; i < work.Count; ++i) {
                    if (Mesh.IsTriangle(work[i]) == false || is_bad(work[i]) == false)
                        continue;
                    Index3i tv = Mesh.GetTriangle(work[i]);
                    for (int k = 0; k < 3; ++k)
                        if (try_remove_vertex(tv[k], true)) {
                            work[i] = addedIds[0];
                            removedNow++;
                            again = true;
                            break;
                        }
                }
            }
            return removedNow;
        }

        // remove u, a vertex of valence 3 with the triangles (u, a, b), (u, b, c), (u, c, a), by the triangle (a, b, c).
        // How far the surface moves: with u moved to its nearest point q in (a, b, c), the three triangles tile (a, b, c)
        // (q in the closed triangle), so the old and the new triangles are within dist(u, (a, b, c)) of each other.
        // (tie: also where it leaves as many defects as before; largestGroup: the new triangle gets the group of the largest of the three, a needle
        // among them does not decide it, else that of the first)
        [MethodImpl(JitHints.Optimize)]
        bool try_remove_vertex(int u, bool largestGroup = false)
        {
            if (Mesh.GetVtxEdgeCount(u) != 3 || Mesh.IsBoundaryVertex(u) || EvaluationLimitReached)
                return false;
            if (hard_fixed(u))
                return false;
            if (has_locks) {
                foreach (int x in Mesh.VtxVerticesItr(u))
                    if (locked(u, x)) return false;
            }
            int[] fan = new int[3];
            int nf = 0;
            foreach (int t in Mesh.VtxTrianglesItr(u)) {
                if (nf == 3) return false;
                fan[nf++] = t;
            }
            if (nf != 3)
                return false;
            // the ring a, b, c in the orientation of the fan
            Index3i t0 = Mesh.GetTriangle(fan[0]);
            int k0 = t0.a == u ? 0 : t0.b == u ? 1 : 2;
            int a = t0[(k0 + 1) % 3], b = t0[(k0 + 2) % 3], c = -1;
            foreach (int t in fan) {
                Index3i tv = Mesh.GetTriangle(t);
                for (int k = 0; k < 3; ++k)
                    if (tv[k] != u && tv[k] != a && tv[k] != b)
                        c = tv[k];
            }
            if (c < 0 || runs3(fan, u, b, c) == false || runs3(fan, u, c, a) == false
                || Mesh.FindTriangle(a, b, c) != DMesh3.InvalidID)
                return false;
            begin_edit();
            removed.Add(fan[0]); removed.Add(fan[1]); removed.Add(fan[2]);
            added.Add(new Index3i(a, b, c)); addedFrom.Add(-1);
            var tri = new Triangle3d(pos(a), pos(b), pos(c));
            // (the distance to the nearest point, not DistPoint3Triangle3.Get: its closed form subtracts terms of the
            // triangle's squared size and loses the distance below about 1e-8 of that size)
            var dist = new DistPoint3Triangle3(pos(u), tri);
            dist.GetSquared();
            double surface = Math.Max(pos(u).Distance(dist.TriangleClosest), dist.Get());
            if (improves(0, surface, true, true) == false)
                return false;
            int from = fan[0];
            if (largestGroup)
                for (int i = 1; i < 3; ++i)
                    if (Mesh.GetTriArea(fan[i]) > Mesh.GetTriArea(from))
                        from = fan[i];
            int gid = Mesh.HasTriangleGroups ? Mesh.GetTriangleGroup(from) : -1;
            var old = new Index3i[3];
            var oldGid = new int[3];
            var references = save_references(removed);
            for (int i = 0; i < 3; ++i) {
                old[i] = Mesh.GetTriangle(fan[i]);
                oldGid[i] = Mesh.HasTriangleGroups ? Mesh.GetTriangleGroup(fan[i]) : -1;
                remove_triangle(fan[i]);
            }
            int tid = Mesh.AppendTriangle(a, b, c, gid);
            if (tid < 0) {
                // (not expected: (a, b, c) does not exist and each of its edges loses a fan triangle) undone
                for (int i = 0; i < 3; ++i) {
                    int back = Mesh.AppendTriangle(old[i].a, old[i].b, old[i].c, oldGid[i]);
                    if (back >= 0) {
                        mark_dirty(back);
                        restore_reference(back, references[i]);
                    }
                }
                return false;
            }
            mark_dirty(tid);
            if (atPosition != null)
                position_remove(u, Mesh.GetVertex(u));
            Mesh.RemoveVertex(u, false, false);
            touched.Add(a); touched.Add(b); touched.Add(c);
            addedIds.Add(tid);
            commit_drift();
            VertexRemovals++;
            return true;
        }

        // does one of the triangles run through u, v, w (in this cyclic order)
        bool runs3(int[] tris, int u, int v, int w)
        {
            foreach (int t in tris) {
                Index3i tv = Mesh.GetTriangle(t);
                if (runs(tv, u, v) && runs(tv, v, w))
                    return true;
            }
            return false;
        }

        // does triangle t run through u then v
        static bool runs(Index3i t, int u, int v)
        {
            return (t.a == u && t.b == v) || (t.b == u && t.c == v) || (t.c == u && t.a == v);
        }

        // move the boundary vertex v to s from its input position along one of its two boundary edges (not to or
        // past their other ends). So that it stays on the input curve over several edits: only along an edge of the
        // input boundary whose other end u is where it was, and towards the same u as before if v was slid already
        [MethodImpl(JitHints.Optimize)]
        bool try_slide(int v, double s)
        {
            Vector3d p;
            if (stopped || Mesh.IsBowtieVertex(v) || inputBoundary.TryGetValue(v, out p) == false)
                return false;
            int before;
            bool slid = slidTowards.TryGetValue(v, out before);
            foreach (int eid in Mesh.VtxEdgesItr(v)) {
                if (Mesh.IsBoundaryEdge(eid) == false)
                    continue;
                Index2i ev = Mesh.GetEdgeV(eid);
                int u = (ev.a == v) ? ev.b : ev.a;
                Vector3d pu;
                if ((slid && u != before) || inputBoundaryEdges.Contains(new Index2i(Math.Min(v, u), Math.Max(v, u))) == false
                    || inputBoundary.TryGetValue(u, out pu) == false || Mesh.GetVertex(u) != pu)
                    continue;
                Vector3d d = pu - p;
                double len = d.Length;
                if (s < len && try_move(v, p + (s / len) * d)) {
                    slidTowards[v] = u;
                    return true;
                }
            }
            return false;
        }

        // move v to p (a boundary vertex only by try_slide)
        [MethodImpl(JitHints.Optimize)]
        bool try_move(int v, Vector3d p, bool removesContact = false)
        {
            if (p == Mesh.GetVertex(v) || double.IsNaN(p.x + p.y + p.z) || hard_fixed(v))
                return false;
            if (AllowedPositionF != null && AllowedPositionF(v, p) == false)
                return false;
            if (stopped)
                return false;
            begin_edit();
            foreach (int t in Mesh.VtxTrianglesItr(v)) {
                removed.Add(t);
                added.Add(Mesh.GetTriangle(t));
                addedFrom.Add(removed.Count - 1);
            }
            movedV = v; movedPos = p;
            bool ok = improves(p.Distance(Mesh.GetVertex(v)), removesContact: removesContact);
            movedV = -1;
            if (ok == false)
                return false;
            set_vertex(v, p);
            foreach (int t in Mesh.VtxTrianglesItr(v))
                mark_dirty(t);
            touched.Add(v);
            commit_drift();
            Moves++;
            return true;
        }

        // move u to pu and w to pw as one edit (a joint move): the triangles of both are removed and added again with their corners
        // in the order they have, the edit is accepted by improves like every other (the counts of the two stars together: no
        // defect more, fewer in all, the orientation rule with the displacement of each triangle's own corners), and its drift is the largest bound of those triangles and of the
        // ghosts at u and w at the new positions. Neither is a boundary vertex or a bowtie, both are in one component (callers: search_pairs)
        [MethodImpl(JitHints.Optimize)]
        internal bool try_move_pair(int u, Vector3d pu, int w, Vector3d pw, bool removesContact = false)
        {
            // (the bound of an edit is that of the component of its first removed triangle, see improves: both vertices must be in it. The
            // callers pass two corners of one triangle; a pair of two components is refused)
            if (movedTogether == false && u != w && componentOf != null && u < componentOf.Length && w < componentOf.Length && componentOf[u] != componentOf[w])
                return false;
            if (u == w || pu == Mesh.GetVertex(u) || pw == Mesh.GetVertex(w) || double.IsNaN(pu.x + pu.y + pu.z) || double.IsNaN(pw.x + pw.y + pw.z)
                || hard_fixed(u) || hard_fixed(w))
                return false;
            if (AllowedPositionF != null && (AllowedPositionF(u, pu) == false || AllowedPositionF(w, pw) == false))
                return false;
            if (stopped)
                return false;
            begin_edit();
            foreach (int t in Mesh.VtxTrianglesItr(u)) {
                removed.Add(t);
                added.Add(Mesh.GetTriangle(t));
                addedFrom.Add(removed.Count - 1);
            }
            int fromU = removed.Count;
            foreach (int t in Mesh.VtxTrianglesItr(w)) {
                // (a triangle at both: once)
                if (removed.IndexOf(t, 0, fromU) >= 0)
                    continue;
                removed.Add(t);
                added.Add(Mesh.GetTriangle(t));
                addedFrom.Add(removed.Count - 1);
            }
            movedV = u; movedPos = pu; movedV2 = w; movedPos2 = pw;
            bool ok = improves(Math.Max(pu.Distance(Mesh.GetVertex(u)), pw.Distance(Mesh.GetVertex(w))), removesContact: removesContact);
            movedV = movedV2 = -1;
            if (ok == false)
                return false;
            set_vertex(u, pu);
            set_vertex(w, pw);
            foreach (int t in removed)
                mark_dirty(t);
            touched.Add(u);
            touched.Add(w);
            commit_drift();
            Moves++;
            JointMoves++;
            if (is_fixed(u) || is_fixed(w))
                JointMovesWithFixedCorner++;
            return true;
        }

        // the vertices by position
        void index_positions()
        {
            // (sized for the vertices: no rehash while it fills; the capacity does not change the order of its entries)
            atPosition = new Dictionary<Vector3d, List<int>>(Mesh.VertexCount);
            canonId = new int[Mesh.MaxVertexID];
            foreach (int vid in Mesh.VertexIndices())
                position_add(vid, Mesh.GetVertex(vid));
        }

        void set_vertex(int v, Vector3d p)
        {
            meshEdits++;
            snapshot_before_edit();
            if (atPosition != null) {
                position_remove(v, Mesh.GetVertex(v));
                position_add(v, p);
            }
            Mesh.SetVertex(v, p);
            // (the cached azimuth ranges of the triangles at v; the callers mark them dirty as well)
            foreach (int t in Mesh.VtxTrianglesItr(v))
                drop_range(t);
            // (the callers mark the triangles dirty as well; here so that no position change keeps a triangle exact)
            if (exactAtStart != null)
                foreach (int t in Mesh.VtxTrianglesItr(v))
                    if (t < exactAtStart.Length)
                        exactAtStart[t] = new Index3i(-1, -1, -1);
        }

        // contract one of the edges of the triangles (shortest first, at most maxLength), the kept vertex at
        // a fixed end, else at either end or the midpoint
        [MethodImpl(JitHints.Optimize)]
        bool collapse_any(params int[] tids)
        {
            var edges = new List<KeyValuePair<double, int>>();
            foreach (int t in tids) {
                Index3i te = Mesh.GetTriEdges(t);
                for (int k = 0; k < 3; ++k) {
                    Index2i ev = Mesh.GetEdgeV(te[k]);
                    double len = Mesh.GetVertex(ev.a).Distance(Mesh.GetVertex(ev.b));
                    if (len <= maxLength_of(ev.a))
                        edges.Add(new KeyValuePair<double, int>(len, te[k]));
                }
            }
            edges.Sort((x, y) => x.Key.CompareTo(y.Key));
            foreach (var e in edges) {
                if (Mesh.IsEdge(e.Value) == false)
                    continue;
                Index2i ev = Mesh.GetEdgeV(e.Value);
                int a = ev.a, b = ev.b;
                Vector3d pa = Mesh.GetVertex(a), pb = Mesh.GetVertex(b);
                bool fa = is_fixed(a), fb = is_fixed(b);
                // (keep b at p)
                if (fa && fb == false) {
                    if (try_collapse(b, a, pa)) return true;
                } else if (fb && fa == false) {
                    if (try_collapse(a, b, pb)) return true;
                } else {
                    if ((OrderVariant & 2) != 0 ? (try_collapse(b, a, pa) || try_collapse(a, b, pb)) : (try_collapse(a, b, pb) || try_collapse(b, a, pa))) return true;
                    if (fa == false && try_collapse(a, b, 0.5 * (pa + pb))) return true;
                }
            }
            return false;
        }

        // the limit of a cap, as a ratio (owner decision 2026-11-23): half the product of the shortest and the longest edge over the degenerate
        // area. For a degenerate triangle (area below that area) the ratio is at most 1 / sin of the angle between the two edges, so a cap
        // has a sine below 1 / CapRatio. A ratio and not the distance of the apex from the longest edge (that test breaks an existing
        // test). The value is the owner's decision, not derived: it is backed by the tilted-lens test of RoundingThinVolumeTests (at 4 and
        // 1 the lens is flipped, not contracted) and by the measurement before #1464, where at 4 FoldedCluster 52 8 4 was not clean and
        // at 1 also ShortEdge and DensePatch (on top of #1464 those no longer fail). With 1024 a cap with a ratio of a few hundred was
        // still contracted (a step with a long edge of 4e-5 to 4e-4: 2 contractions, +0.21 % volume); at 32 it is flipped; a cap below
        // 32 (a ratio of 19 in the same step) is still contracted. See docs/internal/research/ROUNDING_THIN_VOLUME_2026-11.md, "Caps first"
        // A cap needs a nonzero shortest edge and a positive area threshold: with a threshold of 0 (DegenerateArea 0, or an underflow)
        // the test 0 >= 0 would make every bad triangle a cap, also one with a zero-length edge, which a contraction removes
        const double CapRatio = 32;

        [MethodImpl(JitHints.Optimize)]
        void fix_degenerate(int t)
        {
            Index3i tv = Mesh.GetTriangle(t), te = Mesh.GetTriEdges(t);
            int[] order = { 0, 1, 2 };
            double[] len = new double[3];
            for (int k = 0; k < 3; ++k)
                len[k] = -pos(tv[k]).Distance(pos(tv[(k + 1) % 3]));
            Array.Sort(len, order);
            // a cap first: a triangle that is degenerate by its angle, not by a short edge (its shortest and longest edge span CapRatio
            // times the degenerate area at a right angle: the sine of the angle between them is below 1 / CapRatio). A flip of its longest edge
            // removes it and moves no vertex; a contraction of its short edge moves a vertex by the edge's length and with it every
            // triangle of that vertex, which on a short edge across a thin strip changes the volume
            // (docs/internal/research/ROUNDING_THIN_VOLUME_2026-11.md, "Caps first")
            double capArea = areaEps_of(tv.a);
            bool cap = len[2] < 0 && capArea > 0 && 0.5 * len[2] * len[0] >= CapRatio * capArea;
            if (cap && try_flip(te[order[0]]))
                return;
            if (collapse_any(t))
                return;
            // caps: flip the longest edge first; else move the corner opposite the longest edge away from it
            // (the flip of a cap's longest edge was refused above and nothing changed since: not evaluated a second time)
            foreach (int k in order)
                if ((cap && k == order[0]) ? try_zip(te[k]) : (try_flip(te[k]) || try_zip(te[k])))
                    return;
            if (try_strip(t))
                return;
            int kl = order[0];
            int apex = tv[(kl + 2) % 3];
            if (-len[0] <= 0)
                return;
            // height for the degenerate area, and more
            double h = 2 * areaEps_of(apex) / -len[0], bound = maxLength_of(apex);
            // the first step: twice that height; where it underflows to 0 (a component of about 2^-537 to 2^-517: its
            // degenerate area is 0 while its edges are not, and an exactly degenerate triangle is left; before, s stayed
            // 0 and the loop never ended), a few units in the last place of the apex, or at the origin the unit of the
            // bound, as the contact separation does
            double s0 = 2 * h;
            if (!(s0 > 0)) {
                Vector3d ca = pos(apex);
                double largest = Math.Max(Math.Abs(ca.x), Math.Max(Math.Abs(ca.y), Math.Abs(ca.z)));
                s0 = largest > 0 ? 4 * ulp(largest) : ulp(bound);
                if (!(s0 > 0))
                    return;
            }
            if (Mesh.IsBoundaryVertex(apex)) {
                // along the boundary
                for (double s = s0; s <= bound; s *= 4)
                    if (try_slide(apex, s))
                        return;
                return;
            }
            Vector3d e0 = pos(tv[kl]), e1 = pos(tv[(kl + 1) % 3]), c = pos(apex);
            // (unit vectors without a threshold: Normalized returns zero below the absolute MathUtil.Epsilon, which made
            // the moves depend on the scale)
            Vector3d dir = unit(e1 - e0);
            Vector3d off = (c - e0) - (c - e0).Dot(dir) * dir;
            if (unit(off) == Vector3d.Zero) {
                // on the line: towards the centroid of the apex's other neighbours
                Vector3d ctr = Vector3d.Zero;
                int n = 0;
                foreach (int u in Mesh.VtxVerticesItr(apex)) { ctr += pos(u); n++; }
                off = ctr / Math.Max(n, 1) - c;
                off -= off.Dot(dir) * dir;
            }
            off = unit(off);
            if (off == Vector3d.Zero)
                return;
            for (double s = s0; s <= bound; s *= 4)
                if (try_move(apex, c + s * off))
                    return;
        }

        // ---- the position search (docs/internal/design/SAFE_ROUNDING.md section 9) ----

        // the sizes of the search: the room of the vertex over 2^j, j < SearchSizes, the smallest first (as the moves of
        // the passes: the surface moves no farther than the defect needs)
        const int SearchSizes = 8;

        // the 26 directions of the search: the unit vectors along (a, b, c) with a, b, c in -1, 0, 1, not all 0, in the
        // order of a, then b, then c. Fixed axes, no frame of the defect: a 2^k scale keeps them, bit for bit
        internal static readonly Vector3d[] SearchDirections = search_directions();

        static Vector3d[] search_directions()
        {
            var list = new List<Vector3d>();
            for (int a = -1; a <= 1; ++a)
                for (int b = -1; b <= 1; ++b)
                    for (int c = -1; c <= 1; ++c)
                        if (a != 0 || b != 0 || c != 0)
                            list.Add(unit(new Vector3d(a, b, c)));
            return list.ToArray();
        }

        // how far v can still move within the bound: the bound of its component minus the largest bound of its triangles
        // and ghosts where it is now. Only the sizes of the search come from it: the drift of every move it proposes is
        // computed and checked by improves (proposed_drift), as for every edit
        internal double room_at(int v)
        {
            Vector3d p = Mesh.GetVertex(v);
            double most = ghosts_bound(v, v, -1, p);
            foreach (int t in Mesh.VtxTrianglesItr(v)) {
                Index3i tv = Mesh.GetTriangle(t);
                most = Math.Max(most, triangle_bound(t, Mesh.GetVertex(tv.a), Mesh.GetVertex(tv.b), Mesh.GetVertex(tv.c)));
            }
            return maxLength_of(v) - most;
        }

        // the vertices whose search found no move in this round: each is searched once per round (a corner of several
        // defects, eg of the pairs of one triangle, would fail again on the same mesh; after a move of the search the
        // next round searches them again, so the set is not cleared at a move: clearing it there would be as valid
        // and give another result)
        readonly HashSet<int> searchFailed = new HashSet<int>();

        // after the passes: for each defect that is left (the degenerate triangles by id, then the intersecting pairs in
        // their order, each at its first triangle), the search at its corners; returns the moves made. A move is
        // accepted by improves like every edit, so it removes a defect and adds none
        [MethodImpl(JitHints.Optimize)]
        int position_search(List<int> bad, List<Index2i> pairs)
        {
            int before = PositionSearchMoves;
            searchFailed.Clear();
            // (bad is in id order: it comes from degenerate_triangles)
            foreach (int t in bad) {
                if (stopped)
                    break;
                if (Mesh.IsTriangle(t) && is_bad(t)) {
                    if (diag != null) diag_begin(t, -1);
                    search_corners(t);
                    if (diag != null) diag_end();
                }
            }
            foreach (Index2i p in pairs) {
                if (stopped)
                    break;
                if (Mesh.IsTriangle(p.a) && Mesh.IsTriangle(p.b) && intersects(p.a, p.b)) {
                    if (diag != null) diag_begin(p.a, p.b);
                    search_corners(p.a);
                    if (diag != null) diag_end();
                }
            }
            return PositionSearchMoves - before;
        }

        /// <summary>
        /// the last resort for a degenerate triangle that is left after everything else, the removal of tiny components included: the
        /// joint move of two of its corners (search_pairs); true by default. A result that is without a degenerate triangle without it is
        /// the same with it, bit for bit
        /// </summary>
        public bool JointSearch = true;

        /// <summary>
        /// the evaluations the joint stage may use per degenerate triangle it starts with (the proposals that reach improves; the
        /// evaluations that succeeded took at most 301 in the sample of docs/internal/research/ROUNDING_DEGENERATE_LEFT_2026-11.md section 10, a
        /// pair that failed took 1 872 in the samples: a measurement, not a bound). The stage has its own budget so that it does not use up the one of the repair: it
        /// stops at it, or before the repair's effort limit, without setting EvaluationLimitReached
        /// </summary>
        internal int JointStageEvaluationsPerDefect = 1024;

        // the same for the rounds after the first (JointExtension): a triangle that no round repairs takes about 4 000 to 5 000 proposals in
        // them, the repairs of the sample took at most 3 100 (docs/internal/design/SAFE_ROUNDING.md section 9.1.1)
        internal int JointExtensionEvaluationsPerDefect = 4096;

        // the work of the searches that make no move once the extension has been reached (its own rounds, and the rounds 0 after one of its moves,
        // which have its budget) is capped for the whole stage, in proposals that reach improves and in cheap probes: when it is spent, the stage
        // ends. The budget per triangle above is linear in the number of triangles, and so is the cost of the ones the stage cannot repair (about
        // 4 100 proposals and 27 000 probes, 35 to 85 ms each), which a mesh with a few hundred of them would turn into many seconds; with the cap it
        // is the work of about 32 of them. A search that makes a move does not count, so the repairs of any number of triangles go on
        // (docs/internal/design/SAFE_ROUNDING.md section 9.1.1)
        internal const long JointExtensionWastedProposals = 32 * 4096;
        internal const long JointExtensionWastedProbes = 1 << 20;
        // for tests: the caps of this thread are the constants divided by these (0 or 1: the constants; at least 1 remains), so that a test with a
        // divisor reaches the constants themselves (the repair of a Boolean is made inside the thread)
        [ThreadStatic] internal static long WastedProposalsDivisorOnThisThread, WastedProbesDivisorOnThisThread;
        long wastedProposals, wastedProbes;

        bool extension_exhausted()
        {
            return wastedProposals >= Math.Max(1, JointExtensionWastedProposals / Math.Max(1, WastedProposalsDivisorOnThisThread))
                || wastedProbes >= Math.Max(1, JointExtensionWastedProbes / Math.Max(1, WastedProbesDivisorOnThisThread));
        }

        // the largest difference of the two levels (j) of a pair of free corners in the last round of the joint stage (the difference of 3 is
        // the largest an accepted move of the sample of the exact oracle needed); the pairs with a fixed corner have the same level for both
        internal const int JointLevelSpread = 3;

        // the evaluation count and the pair test count at which the joint stage ends (set by joint_stage)
        // (no end before the first stage that sets one)
        long jointEvaluationsEnd, jointPairTestsEnd = long.MaxValue;

        bool joint_stage_over()
        {
            return evaluations >= jointEvaluationsEnd || pairTests >= jointPairTestsEnd;
        }

        // the joint search at the degenerate triangles that are left: rounds of search_pairs at each, until a round makes no move (every
        // move lowers the number of defects, as every edit: improves). The pairs that failed are not tried again unless a vertex of
        // their stars changed (search_pairs); no component that is closed and inside out is searched (a move there makes it no better)
        void joint_stage(ref List<Index2i> pairs, ref List<int> bad)
        {
            // (its own budget, and not past the repair's: no evaluation of the stage sets EvaluationLimitReached)
            jointEvaluationsEnd = Math.Min(maxEvaluations, evaluations + (long)JointStageEvaluationsPerDefect * bad.Count);
            jointPairTestsEnd = pairBudget - (pairBudget >> 4);
            wastedProposals = wastedProbes = 0;
            for (int i = 0; i < pairFailed.Length; ++i)
                pairFailed[i].Clear();
            var insideOut = new Dictionary<int, bool>();
            // (the rounds: 0 the free pairs with one level for both, as before the extension; when a round of 0 makes no move, the rounds of the
            // extension in their order, each only when the earlier ones made none, and after a move of one the stage starts at 0 again. So an input
            // whose degenerate triangles all go in the rounds of 0 has its result as without the extension. The extension has a budget of its own,
            // set where it is first reached, after the one of the rounds of 0 is spent)
            int round = 0;
            bool extended = false;
            int rounds = JointExtension ? JointRounds : 1;
            int skipped = SkipJointRoundsOnThisThread;
            while (bad.Count > 0 && stopped == false) {
                if (round > 0 && extended == false) {
                    extended = true;
                    // (per triangle the stage works on: not those of a closed component that is inside out)
                    int working = 0;
                    foreach (int t in bad)
                        if (Mesh.IsTriangle(t) && in_inside_out_component(t, insideOut) == false)
                            working++;
                    jointEvaluationsEnd = Math.Min(maxEvaluations, evaluations + (long)JointExtensionEvaluationsPerDefect * working);
                }
                int before = JointMoves;
                for (int i = 0; i < bad.Count; ++i) {
                    int t = bad[i];
                    if (stopped || joint_stage_over() || (extended && extension_exhausted())) {
                        // (diagnostics: the triangles of this round that the stage's budget left unsearched)
                        if (diag != null && stopped == false)
                            diag_unsearched(bad, i, round, insideOut);
                        break;
                    }
                    if (Mesh.IsTriangle(t) && is_bad(t) && in_inside_out_component(t, insideOut) == false) {
                        long proposals = JointSearchProposals, probes = JointProbes;
                        if (diag != null) diag_begin_joint(t, round);
                        bool movedPair = search_pairs(t, round);
                        if (diag != null) diag_end();
                        if (movedPair == false && extended) {
                            // (the work of a search that made no move, once the extension has been reached; a round 0 after a move included)
                            wastedProposals += JointSearchProposals - proposals;
                            wastedProbes += JointProbes - probes;
                        }
                    }
                }
                if (JointMoves == before) {
                    do
                        ++round;
                    while (round < rounds && (skipped >> round & 1) != 0);
                    if (round >= rounds)
                        break;
                    continue;
                }
                // (back to round 0 after a move of any round: round 2 leaves out the pairs of one level, so a free pair of one level whose star a
                // move of the extension changed would never be tried again without it. No test covers the restart: in the 29 states of the
                // oracle sample and in 5 500 search cases (seeds 2 and 3) the result is the same without it)
                round = 0;
                // (also where the budget ended the round: the lists are those of the mesh as the moves left it)
                bad = degenerate_triangles();
                if (pairs.Count > 0)
                    pairs = intersecting_pairs();
                // (the budget of the rounds of 0 spent: the extension has one of its own)
                if (joint_stage_over() && (extended || rounds == 1)) {
                    // (diagnostics: the triangles the moves left, unsearched in the round 0 that would follow)
                    if (diag != null)
                        diag_unsearched(bad, 0, 0, insideOut);
                    break;
                }
            }
        }

        // is triangle t in a closed component that is inside out: of negative volume, and no cavity (the memo: one answer for every triangle of a component;
        // a joint move does not change the connectivity, and the sign of an inside out component is not changed by the stage, which skips it)
        bool in_inside_out_component(int t, Dictionary<int, bool> memo)
        {
            bool known;
            if (memo.TryGetValue(t, out known))
                return known;
            var comp = new List<int> { t };
            var seen = new HashSet<int> { t };
            bool closed = true;
            for (int i = 0; i < comp.Count; ++i) {
                Index3i nb = Mesh.GetTriNeighbourTris(comp[i]);
                for (int k = 0; k < 3; ++k) {
                    if (nb[k] == DMesh3.InvalidID) { closed = false; continue; }
                    if (seen.Add(nb[k]))
                        comp.Add(nb[k]);
                }
            }
            bool negative = false;
            if (closed) {
                Vector3d o = Mesh.GetVertex(Mesh.GetTriangle(t).a);
                double volume = 0;
                foreach (int x in comp) {
                    Index3i tv = Mesh.GetTriangle(x);
                    volume += (Mesh.GetVertex(tv.a) - o).Dot((Mesh.GetVertex(tv.b) - o).Cross(Mesh.GetVertex(tv.c) - o)) / 6;
                }
                negative = volume < 0 && !in_the_solid_of_the_others(comp);
            }
            foreach (int x in comp)
                memo[x] = negative;
            return negative;
        }

        // does the closed part comp lie in the solid that the other components bound (winding number above 0, exact): then its negative volume is right, it is a
        // cavity, eg the inner side of a hollow solid or of a shell. A part that really is inside out is not inside a solid, also where the box of another part
        // holds its own. The vertices are asked at up to NestingProbes places of the part and the majority decides: where a part crosses its neighbour by a
        // rounding error, single vertices lie on the wrong side. False (not searched) if the mesh is open: the winding number is not defined then
        const int NestingProbes = 9;

        bool in_the_solid_of_the_others(List<int> comp)
        {
            int c = componentOf[Mesh.GetTriangle(comp[0]).a];
            if (maxLengthC.Length < 2)
                return false;                          // (the only component)
            if (nestingMesh == null) {
                nestingMesh = new DMesh3(Mesh);        // (the moves of the stages change no nesting, but the tree would not fit any more)
                nestingClosed = nestingMesh.IsClosed();
                if (nestingClosed)
                    nestingTree = new DMeshAABBTree3(nestingMesh, true);
            }
            if (!nestingClosed)
                return false;
            var ids = new HashSet<int>();
            foreach (int t in comp) {
                Index3i tv = Mesh.GetTriangle(t);
                ids.Add(tv.a); ids.Add(tv.b); ids.Add(tv.c);
            }
            var vertices = new List<int>(ids);
            vertices.Sort();
            AxisAlignedBox3d bounds = nestingMesh.CachedBounds;
            int probes = Math.Min(NestingProbes, vertices.Count), inside = 0;
            for (int i = 0; i < probes; ++i) {
                Vector3d p = nestingMesh.GetVertex(vertices[(int)((long)i * vertices.Count / probes)]);
                gs.VolumeSampleCells.ExactWinding(nestingMesh, nestingTree, p, bounds, out int winding, t => componentOf[nestingMesh.GetTriangle(t).a] == c);
                if (winding > 0)
                    inside++;
            }
            return 2 * inside > probes;
        }

        // the pairs of vertices whose joint search found no move (as searchFailed): kept for the whole stage, and dropped where a move
        // changes the stars of a vertex of the pair
        // (one set per round of the joint stage: the pairs of a round are other proposals than those of another)
        const int JointRounds = 3;
        internal readonly HashSet<long>[] pairFailed = { new HashSet<long>(EdgeKeyComparer.Instance), new HashSet<long>(EdgeKeyComparer.Instance), new HashSet<long>(EdgeKeyComparer.Instance), new HashSet<long>(EdgeKeyComparer.Instance), new HashSet<long>(EdgeKeyComparer.Instance), new HashSet<long>(EdgeKeyComparer.Instance) };

        /// <summary>
        /// whether the joint stage goes on, where the free pairs with one level for both found no move, first with pairs that include a
        /// corner that is_fixed marks (FixedVertexF, where it applies: JointMovesWithFixedCorner; never a hard-fixed one), then with pairs of free corners with two levels.
        /// True by default; false is the stage of before: the result of an input that has no degenerate triangle left without the
        /// extension is the same with it, bit for bit
        /// </summary>
        public bool JointExtension = true;

        // after a joint move of u and w: the pairs that failed and have a vertex of the stars of u or w (whose triangles and positions the
        // move changed) are searched again. A pair elsewhere whose proposals now meet the moved triangles is not (it only loses a repair)
        internal void forget_failed_pairs(int u, int w)
        {
            bool any = false;
            foreach (HashSet<long> failed in pairFailed)
                any |= failed.Count > 0;
            if (any == false)
                return;
            var changed = new HashSet<int> { u, w };
            foreach (int v in new[] { u, w })
                foreach (int t in Mesh.VtxTrianglesItr(v)) {
                    Index3i tv = Mesh.GetTriangle(t);
                    changed.Add(tv.a); changed.Add(tv.b); changed.Add(tv.c);
                }
            foreach (HashSet<long> failed in pairFailed)
                failed.RemoveWhere(k => changed.Contains((int)(k >> 32)) || changed.Contains((int)(k & 0xFFFFFFFFL)));
        }

        // are there fewer bad triangles at the stars of u and w with u at pu and w at pw than oldBad: the cheap test that
        // improves would apply first (it does not count as an evaluation); with atLeast, also not fewer than that many (the second tier of
        // search_pairs leaves out the proposals that leave none: the first tier had them, and improves refused them)
        internal bool pair_removes_bad(int u, Vector3d pu, int w, Vector3d pw, List<int> star, int oldBad, int atLeast = 0)
        {
            movedV = u; movedPos = pu; movedV2 = w; movedPos2 = pw;
            int n = 0;
            // (stops at the oldBad-th bad triangle: the answer is no)
            foreach (int t in star)
                if (is_bad(Mesh.GetTriangle(t)) && ++n >= oldBad)
                    break;
            movedV = movedV2 = -1;
            return n < oldBad && n >= atLeast;
        }

        // the last resort for degenerate triangle t, where no single corner can move (search_corners found nothing): two of its
        // corners (no boundary vertex, no bowtie) move together, each by its room over 2^j along one of the 26 directions each, the smallest
        // size first. The pairs go in the order of their positions (x, then y, then z), not of their ids; of the proposals only those that
        // leave fewer degenerate triangles at the two stars are given to improves (try_move_pair); the first that improves is made. The
        // rounds of the joint stage (joint_stage) differ in the pairs and the levels j of the two corners:
        //   round 0: the pairs of free corners (not fixed), the same j for both
        //   round 1: the pairs with a fixed corner (FixedVertexF, a preference, never a hard-fixed one: a free corner with a fixed one, then
        //            two fixed ones), the same j for both
        //   round 2: the pairs of free corners with two levels that differ by at most JointLevelSpread (j in the order of their sum)
        // The rounds 1 and 2 go twice over the pairs: first for the proposals that leave no degenerate triangle at the two stars where
        // they have several, then for those that leave fewer but not none (a move that removes one of two triangles that share a corner can
        // make the other one unrepairable; the proposals that leave none were evaluated in the first tier). Proposals probed per pair and tier
        // (the cheap test, no evaluation: with pairFailed once per pair, round and tier until a move changes its stars): 26 * 26 * 8 = 5 408 in
        // rounds 0 and 1, 26 * 26 * 36 = 24 336 in round 2 (the 36 pairs of levels that differ by 1 to 3: 14 + 12 + 10). Per triangle, at most
        // 76 000 with one fixed corner (one free pair, two pairs of round 1, one of round 2, two tiers each in the rounds 1 and 2), 162 000 with three
        // free corners (three pairs, round 2 twice each), against 16 000 for the free pairs alone; the proposals
        // that reach improves are evaluations, bounded by the stage's own budget (JointStageEvaluationsPerDefect, in the rounds after the
        // first JointExtensionEvaluationsPerDefect)
        [MethodImpl(JitHints.Optimize)]
        bool search_pairs(int t, int round = 0)
        {
            Index3i tv = Mesh.GetTriangle(t);
            var free = new List<int>(3);
            var soft = new List<int>(3);
            for (int k = 0; k < 3; ++k) {
                int v = tv[k];
                if (Mesh.IsBoundaryVertex(v) || Mesh.IsBowtieVertex(v))
                    continue;
                // (a hard-fixed corner is in no pair: try_move_pair refuses it; with FixedWhereCoarse false it is not is_fixed in a coarse component)
                if (hard_fixed(v))
                    continue;
                if (is_fixed(v) == false)
                    free.Add(v);
                else
                    soft.Add(v);
            }
            Comparison<int> byPosition = (a, b) => {
                Vector3d pa = Mesh.GetVertex(a), pb = Mesh.GetVertex(b);
                int c = pa.x.CompareTo(pb.x);
                if (c == 0) c = pa.y.CompareTo(pb.y);
                if (c == 0) c = pa.z.CompareTo(pb.z);
                return c != 0 ? c : a.CompareTo(b);
            };
            free.Sort(byPosition);
            soft.Sort(byPosition);
            var candidates = new List<Index2i>(3);
            if (round != 1) {
                for (int i = 0; i < free.Count; ++i)
                    for (int j = i + 1; j < free.Count; ++j)
                        candidates.Add(new Index2i(free[i], free[j]));
            } else {
                foreach (int f in free)
                    foreach (int x in soft)
                        candidates.Add(new Index2i(f, x));
                for (int i = 0; i < soft.Count; ++i)
                    for (int j = i + 1; j < soft.Count; ++j)
                        candidates.Add(new Index2i(soft[i], soft[j]));
            }
            int spread = round == 2 ? JointLevelSpread : 0;
            var star = new List<int>();
            for (int tier = round == 0 ? 1 : 0; tier < 2; ++tier)
                foreach (Index2i pair in candidates) {
                    int u = pair.a, w = pair.b;
                    long pairKey = LockedKey(u, w);
                    if (pairFailed[2 * round + tier].Contains(pairKey))
                        continue;
                    double ru = room_at(u), rw = room_at(w);
                    if (!(ru > 0) || !(rw > 0)) {
                        if (diagRec != null) diagRec.NoRoom++;
                        continue;
                    }
                    star.Clear();
                    foreach (int x in Mesh.VtxTrianglesItr(u))
                        star.Add(x);
                    foreach (int x in Mesh.VtxTrianglesItr(w))
                        if (star.Contains(x) == false)
                            star.Add(x);
                    int oldBad = 0;
                    foreach (int x in star)
                        if (is_bad(x))
                            oldBad++;
                    if (tier == 0 && oldBad < 2)
                        continue;
                    int need = tier == 0 ? 1 : oldBad;
                    // (the first tier ran for this pair, where it had two or more bad triangles: a proposal that leaves none is the same edit,
                    // which improves refused there)
                    int atLeast = tier == 1 && round > 0 && oldBad >= 2 ? 1 : 0;
                    Vector3d cu = Mesh.GetVertex(u), cw = Mesh.GetVertex(w);
                    double rejected = SmallestRejectedDrift;
                    // (the levels in the order of their sum: for the same level the smallest first, 2 * level; the size is the room over
                    // 2^(SearchSizes - 1 - level), a power of two: the same values as the room over 128, doubled, in the order of before the rounds)
                    for (int sum = 0; sum <= 2 * (SearchSizes - 1); ++sum)
                        for (int lu = Math.Max(0, sum - (SearchSizes - 1)); lu <= Math.Min(SearchSizes - 1, sum); ++lu) {
                            int lw = sum - lu;
                            if (round == 2 ? lu == lw : lu != lw)
                                continue;
                            if (Math.Abs(lu - lw) > spread)
                                continue;
                            double su = ru / (1 << (SearchSizes - 1 - lu)), sw = rw / (1 << (SearchSizes - 1 - lw));
                            foreach (Vector3d du in SearchDirections) {
                                Vector3d pu = cu + su * du;
                                foreach (Vector3d dw in SearchDirections) {
                                    Vector3d pw = cw + sw * dw;
                                    JointProbes++;
                                    if (pair_removes_bad(u, pu, w, pw, star, need, atLeast) == false) {
                                        if (diagRec != null) diagRec.ProbeRejected++;
                                        continue;
                                    }
                                    if (joint_stage_over()) {
                                        if (diagRec != null) diagRec.Limit++;
                                        return false;
                                    }
                                    JointSearchProposals++;
                                    if (try_move_pair(u, pu, w, pw)) {
                                        forget_failed_pairs(u, w);
                                        return true;
                                    }
                                    // (as in search_corners: only the rounding of the positions can put a candidate beyond the bound)
                                    SmallestRejectedDrift = rejected;
                                    if (stopped)
                                        return false;
                                }
                            }
                        }
                    pairFailed[2 * round + tier].Add(pairKey);
                }
            return false;
        }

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

        // the evaluation counts at which the search of the current crossing and the whole stage end
        long conflictEvaluationsEnd;

        bool conflict_stage_over()
        {
            return stopped || evaluations >= conflictEvaluationsEnd || pairTests >= jointPairTestsEnd;
        }

        // rounds over the crossings that are left, in the order of intersecting_pairs, until a round makes no move (every move lowers the number
        // of defects: improves). A crossing whose search failed is searched again in a later round only after a move
        void conflict_stage(ref List<Index2i> pairs, ref List<int> bad)
        {
            long wasted = 0;
            jointPairTestsEnd = pairBudget - (pairBudget >> 4);
            var insideOut = new Dictionary<int, bool>();
            bool any = true;
            while (any && stopped == false) {
                any = false;
                // (a corner of several crossings, eg of all pairs of one triangle, is searched once per round)
                var failed = new HashSet<int>();
                foreach (Index2i p in pairs) {
                    if (wasted >= ConflictWastedProposals || stopped || pairTests >= jointPairTestsEnd)
                        break;
                    if (intersects(p.a, p.b) == false || in_inside_out_component(p.a, insideOut) || in_inside_out_component(p.b, insideOut))
                        continue;
                    long before = ConflictSearchProposals;
                    conflictEvaluationsEnd = Math.Min(maxEvaluations, evaluations + ConflictEvaluationsPerDefect);
                    Index3i a = Mesh.GetTriangle(p.a), b = Mesh.GetTriangle(p.b);
                    var corners = new List<int>(6);
                    for (int k = 0; k < 6; ++k) {
                        int v = k < 3 ? a[k] : b[k - 3];
                        if (corners.Contains(v) == false)
                            corners.Add(v);
                    }
                    corners.Sort(conflict_order);
                    if (search_conflicts(corners, failed, false)) {
                        any = true;
                        failed.Clear();
                    } else
                        wasted += ConflictSearchProposals - before;
                }
                if (InitialFalseContacts > 0) {
                    failed.Clear();
                    foreach (List<int> g in false_contacts()) {
                        if (wasted >= ConflictWastedProposals || stopped || pairTests >= jointPairTestsEnd)
                            break;
                        // (a move may have separated it since)
                        List<int> vertices = contact_vertices(g);
                        if (vertices.TrueForAll(v => key(Mesh.GetVertex(v)) == key(Mesh.GetVertex(g[0]))) == false)
                            continue;
                        long before = ConflictSearchProposals;
                        conflictEvaluationsEnd = Math.Min(maxEvaluations, evaluations + ConflictEvaluationsPerDefect);
                        if (search_conflicts(vertices, failed, true)) {
                            any = true;
                            failed.Clear();
                        } else
                            wasted += ConflictSearchProposals - before;
                    }
                }
                if (any) {
                    pairs = intersecting_pairs();
                    bad = degenerate_triangles();
                }
            }
        }

        // can v be moved by the stage: no boundary vertex, no bowtie, not hard-fixed
        bool conflict_movable(int v)
        {
            return Mesh.IsBoundaryVertex(v) == false && Mesh.IsBowtieVertex(v) == false && hard_fixed(v) == false;
        }

        // free corners first, then the ones of is_fixed (a preference), each in the order of their positions, not of their ids
        int conflict_order(int a, int b)
        {
            bool fa = is_fixed(a), fb = is_fixed(b);
            if (fa != fb)
                return fa ? 1 : -1;
            Vector3d pa = Mesh.GetVertex(a), pb = Mesh.GetVertex(b);
            int c = pa.x.CompareTo(pb.x);
            if (c == 0) c = pa.y.CompareTo(pb.y);
            if (c == 0) c = pa.z.CompareTo(pb.z);
            return c != 0 ? c : a.CompareTo(b);
        }

        // the crossings a kept single move at a contact may make (at a crossing: no more than it removes)
        const int ConflictContactCrossings = 4;

        // the corners of a crossing, or (contact) the vertices of a contact the rounding made: on a thin sheet a move of a corner u removes the defect,
        // but makes a crossing with the next triangle of the sheet, so improves refuses every single move. For each corner u: the moves of the position
        // search (26 directions, the room over 2^j) that remove a crossing at u and leave no more of them (at a contact: that make at most
        // ConflictContactCrossings); the corners w of the crossings they make, the most frequent first; then each of those moves of u with the 26 moves
        // of w at the same level j, the smallest first: the first pair that improves accepts is made (try_move_pair)
        [MethodImpl(JitHints.Optimize)]
        bool search_conflicts(List<int> corners, HashSet<int> failed, bool contact)
        {
            var before = new HashSet<long>(EdgeKeyComparer.Instance);
            var after = new HashSet<long>(EdgeKeyComparer.Instance);
            var kept = new List<KeyValuePair<int, Vector3d>>();
            var count = new Dictionary<int, int>();
            var tris = new HashSet<int>();
            var verts = new HashSet<int>();
            foreach (int u in corners) {
                if (failed.Contains(u) || conflict_movable(u) == false)
                    continue;
                double ru = room_at(u);
                if (!(ru > 0)) {
                    failed.Add(u);
                    continue;
                }
                Vector3d cu = Mesh.GetVertex(u);
                // (the crossings at u now; the budget ended within the scan: the count would be incomplete)
                if (star_crossings(u, cu, int.MaxValue, before) == false)
                    return false;
                kept.Clear();
                count.Clear();
                for (int j = SearchSizes - 1; j >= 0; --j)
                    foreach (Vector3d d in SearchDirections) {
                        Vector3d p = cu + ru / (1 << j) * d;
                        if (conflict_stage_over())
                            return false;
                        evaluations++;
                        ConflictSearchProposals++;
                        if (star_crossings(u, p, before.Count + (contact ? ConflictContactCrossings : 0), after) == false || (contact == false && before.IsSubsetOf(after)))
                            continue;
                        kept.Add(new KeyValuePair<int, Vector3d>(j, p));
                        tris.Clear();
                        verts.Clear();
                        foreach (long k in after)
                            if (before.Contains(k) == false) {
                                tris.Add((int)(k >> 32));
                                tris.Add((int)(k & 0xFFFFFFFFL));
                            }
                        foreach (int t in tris) {
                            Index3i tv = Mesh.GetTriangle(t);
                            verts.Add(tv.a); verts.Add(tv.b); verts.Add(tv.c);
                        }
                        foreach (int v in verts) {
                            int n;
                            count.TryGetValue(v, out n);
                            count[v] = n + 1;
                        }
                    }
                var partnersOfU = new List<int>();
                foreach (int v in count.Keys)
                    // (a pair of two components is refused by try_move_pair: not proposed)
                    if (v != u && componentOf[v] == componentOf[u] && conflict_movable(v))
                        partnersOfU.Add(v);
                partnersOfU.Sort((x, y) => count[x] != count[y] ? count[y].CompareTo(count[x]) : conflict_order(x, y));
                foreach (int w in partnersOfU) {
                    double rw = room_at(w);
                    if (!(rw > 0))
                        continue;
                    Vector3d cw = Mesh.GetVertex(w);
                    double rejected = SmallestRejectedDrift;
                    foreach (KeyValuePair<int, Vector3d> m in kept)
                        foreach (Vector3d d in SearchDirections) {
                            if (conflict_stage_over())
                                return false;
                            ConflictSearchProposals++;
                            if (try_move_pair(u, m.Value, w, cw + rw / (1 << m.Key) * d, contact)) {
                                ConflictMoves++;
                                return true;
                            }
                            // (as in search_corners: only the rounding of the positions can put a candidate beyond the bound)
                            SmallestRejectedDrift = rejected;
                        }
                }
                failed.Add(u);
            }
            return false;
        }

        // the crossings of the triangles at u, with u at p (keys LockedKey of the two triangle ids); false, with the set incomplete, if there are more
        // than most, if a triangle at u is degenerate there that is not degenerate now, or if the stage's pair tests end within the scan. Every pair of
        // two triangles at u is a test, k (k - 1) / 2 of them for k triangles, so the budget is asked for each test; the neighbours are charged as
        // improves charges them
        [MethodImpl(JitHints.Optimize)]
        internal bool star_crossings(int u, Vector3d p, int most, HashSet<long> result)
        {
            result.Clear();
            sync_near();
            var star = new List<int>();
            foreach (int t in Mesh.VtxTrianglesItr(u))
                star.Add(t);
            var inStar = new HashSet<int>(star);
            var badNow = new bool[star.Count];
            for (int i = 0; i < star.Count; ++i)
                badNow[i] = is_bad(Mesh.GetTriangle(star[i]));
            movedV = u; movedPos = p;
            bool ok = true;
            for (int i = 0; i < star.Count && ok; ++i)
                ok = badNow[i] || is_bad(Mesh.GetTriangle(star[i])) == false;
            farOf = -1;
            for (int i = 0; i < star.Count && ok; ++i) {
                Index3i t = Mesh.GetTriangle(star[i]);
                Triangle3d T = triangle(t);
                if (ExactTriangleIntersection.IsDegenerate(ref T))
                    continue;
                near(box(t), scratch);
                enumeratedNeighbours += scratch.Count;
                // (the triangles at u are listed by their boxes in the mesh, not at p: each pair of them is added here, once)
                scratch.RemoveAll(inStar.Contains);
                scratch.AddRange(star.GetRange(i + 1, star.Count - i - 1));
                foreach (int x in scratch) {
                    Index3i c = Mesh.GetTriangle(x);
                    Triangle3d C = triangle(c);
                    if (ExactTriangleIntersection.IsDegenerate(ref C))
                        continue;
                    if (far_apart(i, t, ref T, c, ref C))
                        continue;
                    if (pairTests >= jointPairTestsEnd) {
                        ok = false;
                        break;
                    }
                    ExactPairTests++;
                    if (intersects(t, ref T, c, ref C) == false)
                        continue;
                    result.Add(LockedKey(x, star[i]));
                    if (result.Count > most) {
                        ok = false;
                        break;
                    }
                }
            }
            movedV = -1;
            return ok;
        }

        // move one corner of triangle t (the fixed ones last; no boundary vertex, which moves only along the boundary,
        // and no bowtie) by its room over 2^j, the smallest first, along one of the 26 directions: the first move that
        // improves. At most 26 SearchSizes proposals per corner (at the effort limit try_move returns at once, and
        // position_search goes to no further defect)
        [MethodImpl(JitHints.Optimize)]
        bool search_corners(int t)
        {
            Index3i tv = Mesh.GetTriangle(t);
            for (int pass = 0; pass < 2; ++pass)
                for (int k = 0; k < 3; ++k) {
                    int v = tv[k];
                    if (is_fixed(v) == (pass == 0) || Mesh.IsBoundaryVertex(v) || Mesh.IsBowtieVertex(v) || searchFailed.Contains(v))
                        continue;
                    Vector3d c = Mesh.GetVertex(v);
                    double room = room_at(v);
                    // (a room that is 0, negative or not a number: nothing to try)
                    if (!(room > 0)) {
                        if (diagRec != null) diagRec.NoRoom++;
                        continue;
                    }
                    // (room / 2^(SearchSizes - 1), doubled up to the room itself: exact powers of two)
                    double s = room / (1 << (SearchSizes - 1));
                    double rejected = SmallestRejectedDrift;
                    for (int j = 0; j < SearchSizes; ++j, s *= 2)
                        foreach (Vector3d d in SearchDirections) {
                            PositionSearchProposals++;
                            if (try_move(v, c + s * d)) {
                                PositionSearchMoves++;
                                return true;
                            }
                            // (a candidate is within the bound by its size, so only the rounding of its position, a
                            // few ulps of the coordinates, can put it beyond: that is no edit the bound stood against)
                            SmallestRejectedDrift = rejected;
                        }
                    searchFailed.Add(v);
                }
            return false;
        }

        [MethodImpl(JitHints.Optimize)]
        void fix_intersection(int ta, int tb)
        {
            if (AllowZeroVolumePocketRemoval && try_remove_folded_pair(ta, tb))
                return;
            if (collapse_any(ta, tb))
                return;
            Index3i a = Mesh.GetTriangle(ta), b = Mesh.GetTriangle(tb);
            // (the normals without a threshold: GetTriNormal normalizes with the absolute MathUtil.Epsilon)
            Vector3d na = tri_normal(ta), nb = tri_normal(tb);
            // movable vertices first; each along the other triangle's normal (both ways) or towards the centroid
            // of its neighbours, from a few units in the last place up to maxLength
            var verts = new List<KeyValuePair<int, Vector3d>>();
            for (int pass = 0; pass < 2; ++pass)
                for (int k = 0; k < 6; ++k) {
                    int v = (k < 3) ? a[k] : b[k - 3];
                    if (is_fixed(v) == (pass == 0))
                        continue;
                    verts.Add(new KeyValuePair<int, Vector3d>(v, (k < 3) ? nb : na));
                }
            foreach (var vn in verts) {
                int v = vn.Key;
                if (Mesh.IsVertex(v) == false)
                    continue;
                Vector3d p = Mesh.GetVertex(v);
                Vector3d ctr = Vector3d.Zero;
                int n = 0;
                foreach (int u in Mesh.VtxVerticesItr(v)) { ctr += Mesh.GetVertex(u); n++; }
                Vector3d toCtr = (n > 0) ? unit(ctr / n - p) : Vector3d.Zero;
                // (the first step a few units in the last place of p; for p at the origin, of maxLength: an absolute
                // constant would make the steps depend on the scale)
                double bound = maxLength_of(v);
                double ulp = 8 * 2.220446049250313e-16 * Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z)));
                if (!(ulp > 0))
                    ulp = MeshRoundingRepair.ulp(bound);
                if (Mesh.IsBoundaryVertex(v)) {
                    for (double s = ulp; s <= bound; s *= 16)
                        if (try_slide(v, s))
                            return;
                    continue;
                }
                for (double s = ulp; s <= bound; s *= 16) {
                    if (vn.Value.LengthSquared > 0.5 && (try_move(v, p + s * vn.Value) || try_move(v, p - s * vn.Value)))
                        return;
                    if (toCtr.LengthSquared > 0.5 && try_move(v, p + s * toCtr))
                        return;
                }
            }
            Index3i ea = Mesh.GetTriEdges(ta), eb = Mesh.GetTriEdges(tb);
            for (int k = 0; k < 3; ++k)
                if (try_flip(ea[k]) || (Mesh.IsTriangle(tb) && try_flip(eb[k])))
                    return;
        }

        /// <summary> the components that remove_tiny_components decided by clearly_kept alone, and those it tested so (for tests) </summary>
        internal int ClearlyKeptSkipped, ClearlyKeptTested;
        /// <summary> components of at least this many triangles are tested by clearly_kept first (tests may lower it) </summary>
        internal int ClearlyKeptFrom = DefaultClearlyKeptFrom;
        internal const int DefaultClearlyKeptFrom = 4096;
        const int ClearlyKeptBlock = 4096;
        // the relative margin of clearly_kept: two floating-point sums of the same n terms in different orders differ by at most
        // 2 (n - 1) u times the sum of their absolute values, below 1e-7 of it for n below 2^28 (larger components are not tested)
        const double ClearlyKeptMargin = 1e-6;

        // the components of the mesh in the order of connected_components, each walked in its order; null for one that clearly_kept
        // passes over (from ClearlyKeptFrom triangles on). CheckOnThisThread: every component is tested and walked, and
        // lastClearlyKept says whether clearly_kept passed over it (remove_tiny_components then checks it against its own decision)
        internal IEnumerable<List<int>> components_unless_clearly_kept()
        {
            component_labels(Mesh, out int[] compStart, out int[] compTris);
            lastCompStart = compStart;
            lastCompTris = compTris;
            var state = new byte[Mesh.MaxTriangleID];
            var stack = new List<int>();
            var walk = new List<int>();
            for (int c = 0; c + 1 < compStart.Length; ++c) {
                int first = compStart[c], compCount = compStart[c + 1] - first;
                bool tested = compCount >= ClearlyKeptFrom || check;
                ClearlyKeptTested += tested ? 1 : 0;
                lastClearlyKept = tested && ((ClearlyKeptForced && compCount >= ClearlyKeptFrom) || clearly_kept(compTris, first, compCount));
                if (lastClearlyKept && check == false) {
                    ClearlyKeptSkipped++;
                    yield return null;
                    continue;
                }
                walk_component(Mesh, compTris[first], state, stack, walk);
                yield return walk;
            }
        }
        bool lastClearlyKept;
        int[] lastCompStart, lastCompTris;
        /// <summary> (tests) every component of ClearlyKeptFrom triangles or more counts as clearly kept: with CheckOnThisThread the loop must throw
        /// on the first one it decides on, or whose keep shortcut does not hold </summary>
        internal bool ClearlyKeptForced;

        // the components of the triangles across edges (as connected_components finds them): compTris lists the triangles of
        // component c, by increasing id, at compStart[c] .. compStart[c + 1] - 1, and the components are in the order of their
        // smallest triangle id (the order in which connected_components yields them). The neighbours are read in parallel, each
        // triangle into its own slots; the union-find runs serially, joining to the smaller root
        internal static void component_labels(DMesh3 mesh, out int[] compStart, out int[] compTris)
        {
            int n = mesh.MaxTriangleID;
            var nb = new int[3 * n];
            gParallel.ForRange((n + TriangleBlock - 1) / TriangleBlock, (b) => {
                int end = Math.Min(n, (b + 1) * TriangleBlock);
                for (int t = b * TriangleBlock; t < end; ++t) {
                    if (mesh.IsTriangle(t) == false) {
                        nb[3 * t] = nb[3 * t + 1] = nb[3 * t + 2] = -1;
                        continue;
                    }
                    Index3i u = mesh.GetTriNeighbourTris(t);
                    nb[3 * t] = u.a; nb[3 * t + 1] = u.b; nb[3 * t + 2] = u.c;
                }
            });
            var parent = new int[n];
            for (int t = 0; t < n; ++t)
                parent[t] = t;
            int find(int x)
            {
                while (parent[x] != x) {
                    parent[x] = parent[parent[x]];
                    x = parent[x];
                }
                return x;
            }
            for (int t = 0; t < n; ++t) {
                for (int j = 0; j < 3; ++j) {
                    int u = nb[3 * t + j];
                    if (u <= t)
                        continue;
                    int ra = find(t), rb = find(u);
                    if (ra < rb) parent[rb] = ra;
                    else if (rb < ra) parent[ra] = rb;
                }
            }
            // (a root is the smallest id of its component: every join keeps the smaller root)
            var index = new int[n];
            int nc = 0;
            for (int t = 0; t < n; ++t) {
                if (mesh.IsTriangle(t) == false) {
                    index[t] = -1;
                    continue;
                }
                int r = find(t);
                index[t] = r == t ? nc++ : index[r];
            }
            compStart = new int[nc + 1];
            for (int t = 0; t < n; ++t)
                if (index[t] >= 0)
                    compStart[index[t] + 1]++;
            for (int c = 0; c < nc; ++c)
                compStart[c + 1] += compStart[c];
            compTris = new int[compStart[nc]];
            var fill = (int[])compStart.Clone();
            for (int t = 0; t < n; ++t)
                if (index[t] >= 0)
                    compTris[fill[index[t]]++] = t;
        }

        // the component of seed in the order of connected_components (depth first from it, the neighbours pushed in edge order),
        // into comp; state as there, shared by the walks of one labelling (a walk visits only its own component)
        internal static void walk_component(DMesh3 mesh, int seed, byte[] state, List<int> stack, List<int> comp)
        {
            comp.Clear();
            stack.Add(seed);
            state[seed] = 1;
            while (stack.Count > 0) {
                int t = stack[stack.Count - 1];
                stack.RemoveAt(stack.Count - 1);
                state[t] = 2;
                comp.Add(t);
                Index3i nbrs = mesh.GetTriNeighbourTris(t);
                for (int j = 0; j < 3; ++j) {
                    int u = nbrs[j];
                    if (u != DMesh3.InvalidID && state[u] == 0) {
                        stack.Add(u);
                        state[u] = 1;
                    }
                }
            }
        }

        // whether remove_tiny_components' loop would certainly pass over the component (count triangles of compTris from first):
        // not tiny, not thin, and kept by the shortcut of volume_below (so not of numerically zero volume, closed or not). Decided
        // from the same terms as the loop (area, the volume term relative to the same first corner, the box, the largest
        // coordinate), summed over fixed blocks in parallel and added in block order, with the margin ClearlyKeptMargin on every
        // sum the loop adds serially; the box and the largest coordinate are exact in any order. False where anything is not
        // finite or the margins do not decide: then the loop decides as before, so the decisions (and the order of what is
        // removed) are the same
        bool clearly_kept(int[] compTris, int first, int count)
        {
            if (count >= (1 << 28))
                return false;
            int nb = (count + ClearlyKeptBlock - 1) / ClearlyKeptBlock;
            var bArea = new double[nb];
            var bVol = new double[nb];
            var bAbs = new double[nb];
            var bLargest = new double[nb];
            var bBox = new AxisAlignedBox3d[nb];
            // (the loop's reference point: the first corner of the component's smallest triangle, its walk's first)
            Vector3d o = pos(Mesh.GetTriangle(compTris[first]).a);
            gParallel.ForRange(nb, (b) => {
                double sa = 0, sv = 0, sab = 0, lg = 0;
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                int end = Math.Min(count, (b + 1) * ClearlyKeptBlock);
                for (int i = b * ClearlyKeptBlock; i < end; ++i) {
                    int t = compTris[first + i];
                    Index3i tv = Mesh.GetTriangle(t);
                    sa += area(t);
                    Vector3d pa = pos(tv.a), pb = pos(tv.b), pc = pos(tv.c);
                    double term = (pa - o).Dot((pb - o).Cross(pc - o)) / 6;
                    sv += term;
                    sab += Math.Abs(term);
                    box.Contain(pa); box.Contain(pb); box.Contain(pc);
                    lg = Math.Max(lg, Math.Max(pa.MaxAbs, Math.Max(pb.MaxAbs, pc.MaxAbs)));
                }
                bArea[b] = sa; bVol[b] = sv; bAbs[b] = sab; bLargest[b] = lg; bBox[b] = box;
            });
            double sum = 0, vol = 0, abs = 0, largest = 0;
            AxisAlignedBox3d bounds = AxisAlignedBox3d.Empty;
            for (int b = 0; b < nb; ++b) {
                sum += bArea[b]; vol += bVol[b]; abs += bAbs[b];
                largest = Math.Max(largest, bLargest[b]);
                bounds.Contain(bBox[b]);
            }
            const double d = ClearlyKeptMargin;
            int v0 = Mesh.GetTriangle(compTris[first]).a;
            // not tiny: the loop's sum is at least sum (1 - d)
            if (!(sum * (1 - d) >= 1e4 * sizeArea_of(v0)))
                return false;
            // not thin: the loop's |volume| is at least |vol| - d abs, its sum at most sum (1 + d)
            double volLow = Math.Abs(vol) - d * abs;
            if (!(2 * volLow >= maxLength_of(v0) * sum * (1 + d)))
                return false;
            // kept by volume_below's shortcut: every |p - o| is at most the box's diagonal, so the loop's tripleNorms is at most
            // count diag^3 (with its rounding) and its margin at most marginUp; t is at most ulp(largest) sum (1 + d)
            double diag = bounds.Diagonal.Length * (1 + d);
            double tnUp = count * diag * diag * diag * (1 + d);
            double marginUp = (count + 16) * 1.1102230246251565e-16 * tnUp * (1 + d);
            double tUp = ulp(largest) * sum * (1 + d);
            return 2 * (volLow - 8 * marginUp) >= tUp * (1 + d);
        }

        // the connected components of the triangles (across edges), in the order of MeshConnectedComponents.FindConnectedT
        // and each in its order: by increasing smallest triangle id, depth first from it with the neighbours pushed in
        // edge order (the same lists, without its filter delegates and range enumerator). The list is reused: read it
        // before the next component is asked for. Triangles removed while a component is read are not visited again
        internal static IEnumerable<List<int>> connected_components(DMesh3 mesh)
        {
            int n = mesh.MaxTriangleID;
            // 0 not visited, 1 on the stack, 2 done
            var state = new byte[n];
            var stack = new List<int>();
            var comp = new List<int>();
            for (int seed = 0; seed < n; ++seed) {
                if (state[seed] != 0 || mesh.IsTriangle(seed) == false)
                    continue;
                stack.Add(seed);
                state[seed] = 1;
                while (stack.Count > 0) {
                    int t = stack[stack.Count - 1];
                    stack.RemoveAt(stack.Count - 1);
                    state[t] = 2;
                    comp.Add(t);
                    Index3i nbrs = mesh.GetTriNeighbourTris(t);
                    for (int j = 0; j < 3; ++j) {
                        int u = nbrs[j];
                        if (u != DMesh3.InvalidID && state[u] == 0) {
                            stack.Add(u);
                            state[u] = 1;
                        }
                    }
                }
                yield return comp;
                comp.Clear();
            }
        }

        // a closed component as it was before the first edit (#1216): what the removal compares the repaired component with
        sealed class Before
        {
            public double Area, Volume, Largest;
            // six times the volume, exact: Total 2^Exponent (ExactPredicates.TryVolumeSum6Exact)
            public System.Numerics.BigInteger Total;
            public int Exponent;
            // BelowResolution: thinner than ResolutionUlps ulps, or of exactly zero volume; BelowReport: thinner than ReportUlps ulps
            // or than ReportBoundFraction of the bound (what does not make the repair not clean when it is removed)
            public bool Exact, BelowResolution, BelowReport;
        }
        // which components are measured before the edits: those within this factor of the two thresholds of the removal. (A
        // field for the tests only: no edit of the repair is known to take a component from outside twice the thresholds to
        // inside them, none of the 3474 procedural results of the study did, so the branch NotMeasured is reached there
        // with 0: nothing is measured)
        internal double MeasureWindow = 2;
        // how many components the last Apply measured before its edits; -1: it did not measure (nothing to repair and no
        // coarse coordinates, so no edit can follow: the pass over the components is saved)
        internal int MeasuredBefore = -1;
        // per vertex: the index in befores of the measured component it was in, -1 none, -2 more than one (a vertex where two
        // closed components touch)
        int[] beforeOfVertex;
        List<Before> befores;
        // The measurement is lazy (lever 1a, step 2, docs/internal/research/EXACT_BOOLEAN_SPEED_LEVERS_2026-11.md): where it is due (an
        // edit can follow), Apply does not measure at once but only marks it due; the first change of the mesh records the mesh
        // as it is then (snapshot_before_edit, from begin_edit, set_vertex and remove_triangle: every change of the mesh goes
        // through one of them before it is made), and the first before_of measures that mesh: the mesh itself if nothing changed
        // it, else one rebuilt from the record with the same ids (snapshot_mesh). The measurement reads only the triangles' ids
        // and corners, the vertices' ids and positions, and the adjacency across edges (the depth-first order of
        // connected_components, the boundary edges), and in a DMesh3 the adjacency follows from the corners (an edge has at most
        // two triangles, AppendTriangle refuses a third), so the rebuilt mesh gives the measurement of the mesh before the first
        // change, bit for bit, and the removal decides the same. The record is two flat arrays (corners per triangle id,
        // positions per vertex id): a copy of the DMesh3 (thousands of blocks) cost as much in collections as the measurement it
        // saves. The measurement (the connected components and four sums per triangle, on one thread) is saved where the
        // removal never asks: a mesh whose edited components are neither tiny nor thin, as the large results of a boolean
        // (keepSnapshot: the record is taken and kept to the end of the edits for the measured drift, measured_stage, also where no
        // measurement is due)
        bool measureDue, snapshotTaken, keepSnapshot;
        // (the record: per triangle id its corners, -1 for no triangle; per vertex id its position and whether it is a vertex)
        int[] snapTriangles;
        double[] snapPositions;
        bool[] snapIsVertex;
        // for tests: whether the last Apply's measurement was due (where an edit can follow); MeasuredBefore stays -1 where it
        // was due but never asked for (with CheckOnThisThread it is always taken, and compared with one taken at once)
        internal bool MeasurementDue;
        // for tests: Apply on this thread takes the measurement at once where it is due (the reference of the lazy one): the
        // results must be the same
        [ThreadStatic] internal static bool EagerSetupOnThisThread;
        bool eagerSetup;
        // (with CheckOnThisThread: the measurement taken at once, compared with the lazy one)
        int[] checkBeforeOfVertex;
        List<Before> checkBefores;

        // the coordinates and corners of a component's triangles, as the exact volume routines take them
        static void component_arrays(DMesh3 mesh, List<int> comp, out double[] xyz, out int[] corners)
        {
            var index = new Dictionary<int, int>();
            var list = new List<double>();
            corners = new int[3 * comp.Count];
            for (int i = 0; i < comp.Count; ++i) {
                Index3i tv = mesh.GetTriangle(comp[i]);
                for (int k = 0; k < 3; ++k) {
                    if (index.TryGetValue(tv[k], out int id) == false) {
                        index[tv[k]] = id = list.Count / 3;
                        Vector3d p = mesh.GetVertex(tv[k]);
                        list.Add(p.x); list.Add(p.y); list.Add(p.z);
                    }
                    corners[3 * i + k] = id;
                }
            }
            xyz = list.ToArray();
        }

        // measures, before the first edit, the closed components that the removal may meet as tiny or thin: those within twice
        // its two thresholds (a component that is neither then and is tiny or thin after the edits is removed as before #1216,
        // RemovalReasons.NotMeasured: its thickness has halved or its area has). Per component: area, volume, largest coordinate,
        // the exact volume sum, and whether it is thinner than ResolutionUlps units in the last place of its largest coordinate
        // (the test of numerically_zero_volume with that factor: exact for the computed area)
        // (maxVertexID: the largest vertex id of the mesh measured, plus one; a rebuilt record may end at a smaller one, see snapshot_mesh)
        static void measure_components_before(MeshRoundingRepair r, DMesh3 mesh, int maxVertexID, out int[] beforeOfVertex, out List<Before> befores)
        {
            beforeOfVertex = new int[maxVertexID];
            for (int v = 0; v < beforeOfVertex.Length; ++v)
                beforeOfVertex[v] = -1;
            befores = new List<Before>();
            foreach (List<int> comp in connected_components(mesh)) {
                double sum = 0, volume = 0, largest = 0, tripleNorms = 0;
                bool closed = true;
                Vector3d o = mesh.GetVertex(mesh.GetTriangle(comp[0]).a);
                foreach (int t in comp) {
                    Index3i tv = mesh.GetTriangle(t), te = mesh.GetTriEdges(t);
                    Vector3d pa = mesh.GetVertex(tv.a), pb = mesh.GetVertex(tv.b), pc = mesh.GetVertex(tv.c);
                    sum += 0.5 * (pb - pa).Cross(pc - pa).Length;
                    volume += (pa - o).Dot((pb - o).Cross(pc - o)) / 6;
                    tripleNorms += (pa - o).Length * (pb - o).Length * (pc - o).Length;
                    largest = Math.Max(largest, Math.Max(pa.MaxAbs, Math.Max(pb.MaxAbs, pc.MaxAbs)));
                    closed &= mesh.IsBoundaryEdge(te.a) == false && mesh.IsBoundaryEdge(te.b) == false && mesh.IsBoundaryEdge(te.c) == false;
                }
                int v0 = mesh.GetTriangle(comp[0]).a;
                // (twice the thresholds of remove_tiny_components; a sum that is not finite is not below them)
                if (closed == false || !(sum < r.MeasureWindow * 1e4 * r.sizeArea_of(v0) || 2 * Math.Abs(volume) < r.MeasureWindow * r.maxLength_of(v0) * sum))
                    continue;
                var b = new Before() { Area = sum, Volume = volume, Largest = largest };
                component_arrays(mesh, comp, out double[] xyz, out int[] corners);
                b.Exact = ExactPredicates.TryVolumeSum6Exact(xyz, corners, out b.Total, out b.Exponent);
                // (an exact volume of zero is below every resolution: the test of numerically_zero_volume does not decide where the
                // area is so small that its threshold underflows)
                bool zero = b.Exact && b.Total.IsZero;
                b.BelowResolution = zero || numerically_zero_volume(mesh, comp, volume, sum, largest, tripleNorms, ResolutionUlps);
                // (the fraction of the bound: two products in doubles, the fraction times the bound and that times the area in
                // thinner_than, each rounded once; the bound and the area scale exactly with 2^k, so both products and the test
                // do too)
                b.BelowReport = b.BelowResolution || numerically_zero_volume(mesh, comp, volume, sum, largest, tripleNorms, ReportUlps)
                    || thinner_than(mesh, comp, volume, sum, tripleNorms, ReportBoundFraction * r.maxLength_of(v0));
                foreach (int t in comp) {
                    Index3i tv = mesh.GetTriangle(t);
                    for (int k = 0; k < 3; ++k)
                        beforeOfVertex[tv[k]] = (beforeOfVertex[tv[k]] == -1 || beforeOfVertex[tv[k]] == befores.Count) ? befores.Count : -2;
                }
                befores.Add(b);
            }
        }

        // the measurement where it is due: taken at once (EagerSetupOnThisThread), else marked due (see measureDue); with
        // CheckOnThisThread also taken at once, to compare
        void measure_due()
        {
            MeasurementDue = true;
            if (eagerSetup) {
                measure_components_before(this, Mesh, Mesh.MaxVertexID, out beforeOfVertex, out befores);
                MeasuredBefore = befores.Count;
                return;
            }
            measureDue = true;
            if (check)
                measure_components_before(this, Mesh, Mesh.MaxVertexID, out checkBeforeOfVertex, out checkBefores);
        }

        // before a change of the mesh while the measurement is due: the record it is taken from (see measureDue; in parallel over
        // blocks of ids, each id its own slots)
        void snapshot_before_edit()
        {
            if ((measureDue == false && keepSnapshot == false) || snapshotTaken)
                return;
            snapshotTaken = true;
            int nt = Mesh.MaxTriangleID, nv = Mesh.MaxVertexID;
            var tris = new int[3 * nt];
            gParallel.ForRange((nt + TriangleBlock - 1) / TriangleBlock, (b) => {
                int end = Math.Min(nt, (b + 1) * TriangleBlock);
                for (int t = b * TriangleBlock; t < end; ++t) {
                    Index3i tv = Mesh.IsTriangle(t) ? Mesh.GetTriangle(t) : new Index3i(-1, -1, -1);
                    tris[3 * t] = tv.a; tris[3 * t + 1] = tv.b; tris[3 * t + 2] = tv.c;
                }
            });
            var positions = new double[3 * nv];
            var isVertex = new bool[nv];
            gParallel.ForRange((nv + TriangleBlock - 1) / TriangleBlock, (b) => {
                int end = Math.Min(nv, (b + 1) * TriangleBlock);
                for (int v = b * TriangleBlock; v < end; ++v) {
                    if (Mesh.IsVertex(v) == false)
                        continue;
                    isVertex[v] = true;
                    Vector3d p = Mesh.GetVertex(v);
                    positions[3 * v] = p.x; positions[3 * v + 1] = p.y; positions[3 * v + 2] = p.z;
                }
            });
            snapTriangles = tris;
            snapPositions = positions;
            snapIsVertex = isVertex;
        }

        // the mesh of the record, with its ids: the vertices and then the triangles inserted in id order (the adjacency is that of
        // the corners, see measureDue). Its MaxVertexID and MaxTriangleID can be smaller than the record's: a DMesh3 keeps them
        // where the last ids were removed, the rebuild ends at the last live one; the measurement reads no id beyond those and
        // takes the record's vertex count for beforeOfVertex
        DMesh3 snapshot_mesh()
        {
            var m = new DMesh3(false);
            int nv = snapIsVertex.Length, nt = snapTriangles.Length / 3;
            m.BeginUnsafeVerticesInsert();
            for (int v = 0; v < nv; ++v)
                if (snapIsVertex[v] && m.InsertVertex(v, new NewVertexInfo(new Vector3d(snapPositions[3 * v], snapPositions[3 * v + 1], snapPositions[3 * v + 2]))) != MeshResult.Ok)
                    throw new InvalidOperationException("MeshRoundingRepair: the record of the mesh before the edits does not rebuild");
            m.EndUnsafeVerticesInsert();
            m.BeginUnsafeTrianglesInsert();
            for (int t = 0; t < nt; ++t)
                if (snapTriangles[3 * t] >= 0 && m.InsertTriangle(t, new Index3i(snapTriangles[3 * t], snapTriangles[3 * t + 1], snapTriangles[3 * t + 2])) != MeshResult.Ok)
                    throw new InvalidOperationException("MeshRoundingRepair: the record of the mesh before the edits does not rebuild");
            m.EndUnsafeTrianglesInsert();
            if (m.MaxVertexID > nv || m.MaxTriangleID > nt)
                throw new InvalidOperationException("MeshRoundingRepair: the record of the mesh before the edits does not rebuild");
            return m;
        }

        void drop_snapshot()
        {
            snapshotTaken = false;
            snapTriangles = null;
            snapPositions = null;
            snapIsVertex = null;
        }

        // the due measurement, on the mesh before its first change
        void measure_now()
        {
            if (measureDue == false)
                return;
            if (snapshotTaken)
                measure_components_before(this, snapshot_mesh(), snapIsVertex.Length, out beforeOfVertex, out befores);
            else
                measure_components_before(this, Mesh, Mesh.MaxVertexID, out beforeOfVertex, out befores);
            MeasuredBefore = befores.Count;
            measureDue = false;
            if (keepSnapshot == false)
                drop_snapshot();
            if (checkBefores != null) {
                bool same = checkBefores.Count == befores.Count && checkBeforeOfVertex.Length == beforeOfVertex.Length;
                for (int i = 0; same && i < befores.Count; ++i) {
                    Before x = befores[i], y = checkBefores[i];
                    same = x.Area.Equals(y.Area) && x.Volume.Equals(y.Volume) && x.Largest.Equals(y.Largest) && x.Total == y.Total
                        && x.Exponent == y.Exponent && x.Exact == y.Exact && x.BelowResolution == y.BelowResolution && x.BelowReport == y.BelowReport;
                }
                for (int v = 0; same && v < beforeOfVertex.Length; ++v)
                    same = beforeOfVertex[v] == checkBeforeOfVertex[v];
                checkBefores = null;
                checkBeforeOfVertex = null;
                if (same == false)
                    throw new InvalidOperationException("MeshRoundingRepair: the lazy measurement before the edits differs from one taken at once");
            }
        }

        // the measurement of the component before the edits, or null: not measured, or its vertices do not name one
        // measured component (the edits add no vertex and stay within a component, so every vertex of the component was in
        // it then; a vertex shared with another measured component names none)
        Before before_of(List<int> comp)
        {
            measure_now();
            if (beforeOfVertex == null)
                return null;
            int found = -1;
            foreach (int t in comp) {
                Index3i tv = Mesh.GetTriangle(t);
                for (int k = 0; k < 3; ++k) {
                    int b = tv[k] < beforeOfVertex.Length ? beforeOfVertex[tv[k]] : -1;
                    if (b == -2)
                        continue;
                    if (b == -1 || (found >= 0 && b != found))
                        return null;
                    found = b;
                }
            }
            return found >= 0 ? befores[found] : null;
        }

        /// <summary> true when apply() skipped repair_passes because every component was already unconditionally doomed (#2478, lever 1 variant 1A) </summary>
        internal bool EarlyRemovedAllDoomed;
        // for tests: disable the all-doomed early exit on this thread (the reference path before #2478)
        [ThreadStatic] internal static bool NoEarlyDoomedExitOnThisThread;

        // (#2478, lever 1 variant 1A): true when every component of the unedited mesh is a closed sub-resolution shell
        // that remove_tiny_components() removes with Resolvable == false (decided on the exact result before repair edits,
        // so sub-resolution slivers are not inflated by fix_degenerate / position_search when every component is doomed):
        // - has an initial degenerate triangle, is tiny/thin/zero-volume, passes the ScaleDisparity guard, and is
        //   BelowResolution (< 4 ulps, measured before the edits), OR
        // - has no initial degenerate triangle, is ZeroVolume (< 1 ulp), and cannot be touched by any edit (no initial
        //   intersecting pair, no vertex at a shared position in atPosition, and no vertex shared with another component;
        //   otherwise an edit could mark it touched and change its RemovalReason from ZeroVolume to BelowResolution).
        // Requires RemoveTinyComponents, !FixedHard, !KeepWhenEmptied, and bad.Count > 0 (guaranteeing remove_tiny_components
        // runs on master). Pure read-only check: returns false on the first non-doomed component without touching ClearlyKept*
        // counters or triggering lazy measurement (measure_now / MeasuredBefore / checkBefores stay untouched).
        [MethodImpl(JitHints.Optimize)]
        bool all_components_doomed(List<int> bad, List<Index2i> pairs)
        {
            if (RemoveTinyComponents == false || FixedHard || KeepWhenEmptied || bad.Count == 0)
                return false;
            component_labels(Mesh, out int[] compStart, out int[] compTris);
            int numComps = compStart.Length - 1;
            if (numComps <= 0)
                return false;
            for (int c = 0; c < numComps; ++c) {
                int first = compStart[c], compCount = compStart[c + 1] - first;
                if (compCount >= ClearlyKeptFrom && clearly_kept(compTris, first, compCount))
                    return false;
            }
            int[] vtxComp = null;
            if (numComps > 1) {
                vtxComp = new int[Mesh.MaxVertexID];
                for (int c = 0; c < numComps; ++c) {
                    int tag = c + 1;
                    for (int i = compStart[c]; i < compStart[c + 1]; ++i) {
                        Index3i tv = Mesh.GetTriangle(compTris[i]);
                        for (int k = 0; k < 3; ++k) {
                            int v = tv[k];
                            int prev = vtxComp[v];
                            if (prev == 0) vtxComp[v] = tag;
                            else if (prev != tag) vtxComp[v] = -1;
                        }
                    }
                }
            }
            var isBad = new bool[Mesh.MaxTriangleID];
            foreach (int t in bad)
                isBad[t] = true;
            bool[] inPair = null;
            if (pairs.Count > 0) {
                inPair = new bool[Mesh.MaxTriangleID];
                foreach (Index2i pr in pairs) {
                    if (pr.a >= 0 && pr.a < inPair.Length) inPair[pr.a] = true;
                    if (pr.b >= 0 && pr.b < inPair.Length) inPair[pr.b] = true;
                }
            }
            bool[] inSharedPos = null;
            if (atPosition != null) {
                foreach (List<int> list in atPosition.Values) {
                    if (list.Count > 1) {
                        if (inSharedPos == null)
                            inSharedPos = new bool[Mesh.MaxVertexID];
                        foreach (int v in list)
                            inSharedPos[v] = true;
                    }
                }
            }
            var state = new byte[Mesh.MaxTriangleID];
            var stack = new List<int>();
            var walk = new List<int>();
            for (int c = 0; c < numComps; ++c) {
                walk_component(Mesh, compTris[compStart[c]], state, stack, walk);
                bool closed = true, hasBad = false, mayEdit = false, hasUniqueVtx = vtxComp == null;
                double sum = 0, volume = 0, largest = 0, tripleNorms = 0;
                Vector3d o = pos(Mesh.GetTriangle(walk[0]).a);
                foreach (int t in walk) {
                    Index3i tv = Mesh.GetTriangle(t), te = Mesh.GetTriEdges(t);
                    closed &= Mesh.IsBoundaryEdge(te.a) == false && Mesh.IsBoundaryEdge(te.b) == false && Mesh.IsBoundaryEdge(te.c) == false;
                    if (closed == false)
                        return false;
                    hasBad |= isBad[t];
                    if (vtxComp != null) {
                        if (vtxComp[tv.a] > 0 || vtxComp[tv.b] > 0 || vtxComp[tv.c] > 0) hasUniqueVtx = true;
                        if (hasBad == false && (vtxComp[tv.a] < 0 || vtxComp[tv.b] < 0 || vtxComp[tv.c] < 0)) mayEdit = true;
                    }
                    if (hasBad == false) {
                        if (inPair != null && inPair[t]) mayEdit = true;
                        if (inSharedPos != null && (inSharedPos[tv.a] || inSharedPos[tv.b] || inSharedPos[tv.c])) mayEdit = true;
                    }
                    sum += area(t);
                    Vector3d pa = pos(tv.a), pb = pos(tv.b), pc = pos(tv.c);
                    volume += (pa - o).Dot((pb - o).Cross(pc - o)) / 6;
                    tripleNorms += (pa - o).Length * (pb - o).Length * (pc - o).Length;
                    largest = Math.Max(largest, Math.Max(pa.MaxAbs, Math.Max(pb.MaxAbs, pc.MaxAbs)));
                }
                int v0 = Mesh.GetTriangle(walk[0]).a;
                bool tiny = sum < 1e4 * sizeArea_of(v0), thin = 2 * Math.Abs(volume) < maxLength_of(v0) * sum;
                // (when hasBad && (tiny || thin), zeroVolume is not needed here; avoids a redundant exact volume check)
                bool zeroVolume = (hasBad && (tiny || thin)) ? false : numerically_zero_volume(Mesh, walk, volume, sum, largest, tripleNorms);
                if (tiny == false && thin == false && zeroVolume == false)
                    return false;
                if (hasBad == false) {
                    if (zeroVolume == false || mayEdit)
                        return false;
                    continue;
                }
                if (tiny == false && Math.Abs(volume) >= 1e-3 * sum * Math.Sqrt(sum))
                    return false;
                // Defensive guard mirroring before_of(): if every vertex of a closed component were shared with another
                // component (bowtie), measure_components_before marks all of them -2 so before_of returns null (NotMeasured).
                if (hasUniqueVtx == false)
                    return false;
                if (!(sum < MeasureWindow * 1e4 * sizeArea_of(v0) || 2 * Math.Abs(volume) < MeasureWindow * maxLength_of(v0) * sum))
                    return false;
                // Reachable (sum == 0 on all-zero-area components, or subnormal scale); conservatively falls back to
                // the normal repair passes (numerically_zero_volume -> volume_below also returns false when resT < MinNormal).
                double resT = ResolutionUlps * ulp(largest) * sum;
                if (!(resT >= ExactPredicates.MinNormal) || numerically_zero_volume(Mesh, walk, volume, sum, largest, tripleNorms, ResolutionUlps) == false)
                    return false;
            }
            return true;
        }

        // Closed components that the repair edited (or that keep a degenerate triangle) and that are tiny or thin by the bound
        // go if (#1216, owner 2026-11-22)
        // - they were thinner than ResolutionUlps units in the last place of their largest coordinate before the edits (their
        //   coordinates do not resolve them: the slivers between nearly coincident surfaces), or
        // - a defect is left in them (a degenerate triangle, an intersecting pair, a contact the rounding made), or
        // - the edits changed their volume by more than a factor 2 or turned it over (the repair has mangled them: their own
        //   triangles were below the degenerate area), or
        // - they were not measured before the edits (neither tiny nor thin then, within a factor 2).
        // Otherwise they stay: a thin solid of the exact result that the repair left as it was (before #1216 every such
        // component went, whatever the size of the edit and whatever it left). Of the last three kinds, those that were at least
        // ReportUlps ulps and ReportBoundFraction of the bound thick before the edits (and the unmeasured ones) are solids that
        // matter at the scale of the mesh: they are counted in RemovedResolvable and the repair is not clean; thinner ones are
        // listed only (the slivers between copies a few ulps apart reach some tens of ulps of their own largest coordinate where
        // they lie near a coordinate plane; the residues of an earlier rounding in a chain are as thick as its drift). Untouched components go as before (#1067):
        // those of numerically zero volume (thickness 2 |V| / area below the ulp of the largest coordinate, any orientation,
        // whatever encloses them) and tiny ones that are inside out and enclosed by nothing (a residue). Called only when the
        // repair edited or found something: a mesh with nothing to repair keeps such components (reported by NotCleanReason),
        // but for those of a Boolean result that lie on the wrong side of the surface (remove_misplaced_parts).
        // Every removed component is listed in RemovedComponentInfos
        [MethodImpl(JitHints.Optimize)]
        int remove_tiny_components(List<int> bad, List<Index2i> pairs)
        {
            // (marks instead of hash sets; the components in the order of MeshConnectedComponents.FindConnectedT, each
            // in its order, so the sums below are the same, bit for bit)
            var isBad = new bool[Mesh.MaxTriangleID];
            foreach (int t in bad)
                isBad[t] = true;
            var isTouched = new bool[Mesh.MaxVertexID];
            // (the edits add no vertices: every touched id is below MaxVertexID)
            foreach (int v in touched)
                isTouched[v] = true;
            // what else counts as a defect left in a component: the triangles of an intersecting pair, the vertices of a
            // contact the rounding made
            var inPair = new bool[Mesh.MaxTriangleID];
            foreach (Index2i pr in pairs) {
                if (pr.a >= 0 && pr.a < inPair.Length) inPair[pr.a] = true;
                if (pr.b >= 0 && pr.b < inPair.Length) inPair[pr.b] = true;
            }
            bool[] inContact = null;
            if (PointIdF != null && atPosition != null) {
                foreach (List<int> group in false_contacts()) {
                    if (inContact == null)
                        inContact = new bool[Mesh.MaxVertexID];
                    foreach (int v in group)
                        inContact[v] = true;
                }
            }
            // the components to remove, decided first and removed after the loop: removing a closed component changes no
            // other component, so the decisions are the same as when removing on the way (and in the same order).
            // before1216: what the rule before #1216 would remove (every edited tiny or thin component), for KeepWhenEmptied
            var remove = new List<int[]>();
            var infos = new List<RemovedComponentInfo>();
            var before1216 = new List<int[]>();
            int before1216Tris = 0, invertedTris = 0;
            List<int[]> inverted = null;
            List<RemovedComponentInfo> invertedInfos = null;
            // (the components by a labelling: a large one that is certainly neither tiny, nor thin, nor of numerically zero volume
            // is passed over without its depth-first walk; every other one is walked as connected_components walks it, in the same
            // order of components: components_unless_clearly_kept)
            lastCompStart = lastCompTris = null;
            foreach (List<int> comp in components_unless_clearly_kept()) {
                if (comp == null)
                    continue;
                bool kept = lastClearlyKept;
                bool hasBad = false, defect = false;
                double sum = 0, volume = 0, largest = 0, tripleNorms = 0;
                AxisAlignedBox3d bounds = AxisAlignedBox3d.Empty;
                // (the volume relative to a point of the component, against cancellation far from the origin)
                Vector3d o = pos(Mesh.GetTriangle(comp[0]).a);
                foreach (int t in comp) {
                    Index3i tv = Mesh.GetTriangle(t);
                    hasBad |= isBad[t] || isTouched[tv.a] || isTouched[tv.b] || isTouched[tv.c];
                    defect |= isBad[t] || inPair[t] || (inContact != null && (inContact[tv.a] || inContact[tv.b] || inContact[tv.c]));
                    sum += area(t);
                    Vector3d pa = pos(tv.a), pb = pos(tv.b), pc = pos(tv.c);
                    bounds.Contain(pa); bounds.Contain(pb); bounds.Contain(pc);
                    double term = (pa - o).Dot((pb - o).Cross(pc - o)) / 6;
                    volume += term;
                    tripleNorms += (pa - o).Length * (pb - o).Length * (pc - o).Length;
                    largest = Math.Max(largest, Math.Max(pa.MaxAbs, Math.Max(pb.MaxAbs, pc.MaxAbs)));
                }
                // tiny, or (closed) thinner than maxLength: a slab of thickness h has about volume = h area / 2
                int v0 = Mesh.GetTriangle(comp[0]).a;
                bool tiny = sum < 1e4 * sizeArea_of(v0), thin = 2 * Math.Abs(volume) < maxLength_of(v0) * sum;
                // numerically zero volume (#1067): see numerically_zero_volume
                // (closed first: the exact test is for closed components only, and costs a pass over the component)
                bool closed = true;
                foreach (int t in comp) {
                    Index3i te = Mesh.GetTriEdges(t);
                    closed &= Mesh.IsBoundaryEdge(te.a) == false && Mesh.IsBoundaryEdge(te.b) == false && Mesh.IsBoundaryEdge(te.c) == false;
                }
                bool zeroVolume = closed && numerically_zero_volume(Mesh, comp, volume, sum, largest, tripleNorms);
                if (kept) {
                    // (and the keep shortcut of volume_below held for the zero-volume threshold: clearly_kept certifies the shortcut,
                    // not only its answer)
                    double shortcutMargin = (comp.Count + 16) * 1.1102230246251565e-16 * tripleNorms;
                    if (tiny || thin || zeroVolume || !(2 * (Math.Abs(volume) - 8 * shortcutMargin) >= ulp(largest) * sum))
                        throw new InvalidOperationException("MeshRoundingRepair: clearly_kept passed over a component that the loop decides on");
                    ClearlyKeptSkipped++;
                }
                if (tiny == false && thin == false && zeroVolume == false)
                    continue;
                // (only closed ones: an open component may close the rest by position, eg sheets that touch along an
                // edge with their own vertices; removing it would leave holes)
                if (closed == false)
                    continue;
                if (hasBad == false) {
                    // untouched by the edits (#1067): kept as it is, unless
                    // - its volume is numerically zero: a closed sheet whose thickness 2 |V| / area is below the unit in the last place
                    //   of its largest coordinate has no thickness that its coordinates can tell from zero (the p0008 residue: a
                    //   double-sided sheet of thickness 2e-18 at coordinates of 0.3, whatever its orientation, whatever encloses it;
                    //   the solid it was cut from is gone). A sheet with a thickness of a few ulps is a solid that its coordinates
                    //   can resolve, and stays; or
                    // - it is tiny, inside out and enclosed by nothing (below): a residue that NotCleanReason reports as inside out.
                    //   Only tiny ones: a thin one may be a real foil that merely has the wrong orientation, which is reported,
                    //   not deleted. A cavity (enclosed) is a legitimate result and stays. (The exact sign of the volume is a
                    //   pre-filter: the nesting test flags only inside-out components, but builds trees)
                    if (zeroVolume) {
                        int[] ids = comp.ToArray();
                        remove.Add(ids);
                        before1216.Add(ids);
                        before1216Tris += ids.Length;
                        infos.Add(removed_info(comp.Count, sum, volume, largest, bounds, RemovalReasons.ZeroVolume));
                        continue;
                    }
                    if (tiny) {
                        int[] ids = comp.ToArray();
                        if (gs.MeshPostRepairCleanup.volume_sign(Mesh, ids) < 0) {
                            (inverted ?? (inverted = new List<int[]>())).Add(ids);
                            invertedTris += ids.Length;
                            (invertedInfos ?? (invertedInfos = new List<RemovedComponentInfo>())).Add(removed_info(comp.Count, sum, volume, largest, bounds, RemovalReasons.InsideOutResidue));
                        }
                    }
                    continue;
                }
                // never as thin a component that holds real volume for its area (a sphere has |V| = 0.094 A^1.5, a slab
                // of thickness h about h A / 2): thin by the bound but not by its shape, it is kept and counted
                // (ScaleDisparity, not clean). Tiny components go, as decided (SAFE_ROUNDING.md section 1). (Before the
                // rule of #1216, so that such a component is counted as it was)
                if (tiny == false && Math.Abs(volume) >= 1e-3 * sum * Math.Sqrt(sum)) {
                    ScaleDisparity++;
                    if (scaleDisparityLocated == false) {
                        scaleDisparityAt = bounds.Center;
                        scaleDisparityLocated = true;
                    }
                    continue;
                }
                int[] edited = comp.ToArray();
                before1216.Add(edited);
                before1216Tris += edited.Length;
                // the rule of #1216
                Before b = before_of(comp);
                RemovalReasons reason;
                if (b == null || b.Exact == false)
                    reason = RemovalReasons.NotMeasured;
                else if (b.BelowResolution)
                    reason = RemovalReasons.BelowResolution;
                else if (defect)
                    reason = RemovalReasons.StillDefective;
                else if (volume_changed(b, comp))
                    reason = RemovalReasons.VolumeChanged;
                else if (zeroVolume)
                    // (numerically zero after the edits, though neither below the resolution before nor changed by a factor 2:
                    // its area has grown; no thickness is left that its coordinates can tell from zero, #1067)
                    reason = RemovalReasons.ZeroVolume;
                else
                    continue;
                remove.Add(edited);
                RemovedComponentInfo info = reason == RemovalReasons.NotMeasured ? removed_info(comp.Count, sum, volume, largest, bounds, reason)
                    : removed_info(comp.Count, b.Area, b.Volume, b.Largest, bounds, reason);
                // (what makes the repair not clean: a solid of ReportUlps ulps and ReportBoundFraction of the bound or more that did
                // not survive the repair)
                info.Resolvable = reason == RemovalReasons.NotMeasured || (reason != RemovalReasons.BelowResolution && b.BelowReport == false);
                if (reason == RemovalReasons.ZeroVolume) {
                    // (as it is now: what the report says of a zero volume)
                    bool resolvable = info.Resolvable;
                    RemovedComponentInfo measured = info;
                    info = removed_info(comp.Count, sum, volume, largest, bounds, reason);
                    info.Resolvable = resolvable;
                    keep_measured_before(info, measured);
                }
                infos.Add(info);
            }
            gs.MeshPostRepairCleanup.FlaggedInvertedEvaluator invEval = null;
            Func<List<int[]>, List<int[]>, List<int[]>> evalFlagged = (cands, gone) => {
                if (DisableFastFlaggedInvertedOnThisThread || lastCompStart == null)
                    return flagged_inverted(cands, gone);
                if (invEval == null)
                    invEval = new gs.MeshPostRepairCleanup.FlaggedInvertedEvaluator(Mesh, lastCompStart, lastCompTris);
                FastFlaggedInvertedCalls++;
                List<int[]> fast = invEval.Evaluate(cands, gone);
                if (check) {
                    List<int[]> reference = flagged_inverted(cands, gone);
                    bool sameList = reference.Count == fast.Count;
                    for (int k = 0; sameList && k < reference.Count; ++k)
                        sameList = reference[k].Length == fast[k].Length && reference[k][0] == fast[k][0];
                    if (sameList == false)
                        throw new InvalidOperationException($"MeshRoundingRepair: fast flagged_inverted ({fast.Count}) differs from reference ({reference.Count})");
                }
                return fast;
            };
            List<int[]> oldFlagged = null;
            bool oldFlaggedComputed = false;
            // never all of a non-empty mesh whose input was itself thin or tiny (#985, KeepWhenEmptied): the scale is that
            // of the largest component, so a flattened or long thin solid is thin or tiny by its own diagonal. Then nothing
            // is removed (every component stays, so that no cavity is lost) and each is counted as ScaleDisparity: the
            // repair is not clean. Without KeepWhenEmptied a result of thin pieces only goes (the slivers of A - A',
            // owner 2026-11-16). Judged on what the rule before #1216 would remove, so that the result and its verdict are
            // those of before where that rule would have emptied the mesh
            if (KeepWhenEmptied && before1216.Count > 0 && (DisableFastFlaggedInvertedOnThisThread || before1216Tris + invertedTris >= Mesh.TriangleCount)) {
                var all = new List<int[]>(before1216);
                if (inverted != null) {
                    oldFlagged = evalFlagged(inverted, before1216);
                    oldFlaggedComputed = true;
                    all.AddRange(oldFlagged);
                }
                int triangles = 0;
                foreach (int[] comp in all)
                    triangles += comp.Length;
                if (triangles == Mesh.TriangleCount)
                    return keep_all(all);
            }
            if (inverted != null) {
                // (the nesting is judged on the mesh without the edited components that go, as they are removed before: a
                // tiny solid that encloses a residue does not make it a cavity; a copy with the same ids. Only the
                // components it flags as inside out go. Since #1216 fewer edited components go, which changes the nesting
                // depth of what they enclose: a residue goes only if it is inside out both without the components that go
                // now and without those the rule before #1216 removed, so that nothing goes that stayed before)
                bool same = remove.Count == before1216.Count;
                if (DisableFastFlaggedInvertedOnThisThread) {
                    HashSet<int[]> old = same ? null : new HashSet<int[]>(flagged_inverted(inverted, before1216));
                    var flaggedInfos = new List<RemovedComponentInfo>();
                    foreach (int[] comp in flagged_inverted(inverted, remove))
                        if (same || old.Contains(comp)) {
                            remove.Add(comp);
                            flaggedInfos.Add(invertedInfos[inverted.IndexOf(comp)]);
                        }
                    infos.AddRange(flaggedInfos);
                } else {
                    List<int[]> flaggedRemove = evalFlagged(inverted, remove);
                    if (flaggedRemove.Count > 0) {
                        HashSet<int[]> old = null;
                        if (same == false) {
                            List<int[]> flaggedOld = oldFlaggedComputed ? oldFlagged : evalFlagged(flaggedRemove, before1216);
                            old = new HashSet<int[]>(flaggedOld);
                        }
                        var flaggedInfos = new List<RemovedComponentInfo>();
                        foreach (int[] comp in flaggedRemove)
                            if (same || old.Contains(comp)) {
                                remove.Add(comp);
                                flaggedInfos.Add(invertedInfos[inverted.IndexOf(comp)]);
                            }
                        infos.AddRange(flaggedInfos);
                    }
                }
            }
            // (after the inverted residues: they are judged against the parts removed so far, as before #3609)
            add_enclosed_parts(remove, infos);
            // (the rule of KeepWhenEmptied also where only what lay inside of the removed parts was left)
            if (KeepWhenEmptied && remove.Count > 0) {
                int triangles = 0;
                foreach (int[] comp in remove)
                    triangles += comp.Length;
                if (triangles == Mesh.TriangleCount)
                    return keep_all(remove);
            }
            return remove_components(remove, infos);
        }

        // KeepWhenEmptied: all, every component of the mesh, would go; nothing goes, and each is counted as ScaleDisparity
        int keep_all(List<int[]> all)
        {
            // (the first guard is equivalent: a component kept in the loop for its volume has triangles that are not in all, so it never gets here)
            if (scaleDisparityLocated == false && all.Count > 0 && all[0].Length > 0) {
                AxisAlignedBox3d first = AxisAlignedBox3d.Empty;
                foreach (int t in all[0]) {
                    Index3i tv = Mesh.GetTriangle(t);
                    first.Contain(pos(tv.a)); first.Contain(pos(tv.b)); first.Contain(pos(tv.c));
                }
                scaleDisparityAt = first.Center;
                scaleDisparityLocated = true;
            }
            ScaleDisparity += all.Count;
            KeptWhenEmptied += all.Count;
            return 0;
        }

        // removes the components and lists them; the number of triangles removed
        int remove_components(List<int[]> remove, List<RemovedComponentInfo> infos)
        {
            int count = 0;
            for (int i = 0; i < remove.Count; ++i) {
                removedFrom.Add(componentOf[Mesh.GetTriangle(remove[i][0]).a]);
                foreach (int t in remove[i])
                    remove_triangle(t, true);
                count += remove[i].Length;
                RemovedComponents++;
                RemovedComponentInfos.Add(infos[i]);
                if (infos[i].Resolvable)
                    RemovedResolvable++;
            }
            if (count > 0) {
                RemovedTriangles += count;
                if (atPosition != null) {
                    atPosition.Clear();
                    foreach (int vid in Mesh.VertexIndices())
                        position_add(vid, Mesh.GetVertex(vid));
                }
                rebuild_tree();
            }
            return count;
        }

        // of the tiny inside-out candidates, those that are inside out in the mesh without the components of gone (in the
        // order of the candidates)
        List<int[]> flagged_inverted(List<int[]> candidates, List<int[]> gone)
        {
            var rest = new DMesh3(Mesh);
            foreach (int[] comp in gone)
                foreach (int t in comp)
                    rest.RemoveTriangle(t);
            var flagged = new bool[Mesh.MaxTriangleID];
            foreach (int[] fc in gs.MeshPostRepairCleanup.FindInvertedComponents(rest))
                foreach (int t in fc)
                    flagged[t] = true;
            var result = new List<int[]>();
            for (int i = 0; i < candidates.Count; ++i)
                if (flagged[candidates[i][0]])
                    result.Add(candidates[i]);
            return result;
        }

        /// <summary>
        /// an edited ZeroVolume component is listed with its values after the edits (zero), but what OnlyThinRemovedBlocks judges (#2642) is
        /// what was measured before them: area, volume and thickness of the component as it was, and MeasuredBefore true
        /// </summary>
        internal static void keep_measured_before(RemovedComponentInfo listed, RemovedComponentInfo before)
        {
            listed.MeasuredArea = before.Area; listed.MeasuredVolume = before.Volume; listed.MeasuredThickness = before.Thickness; listed.MeasuredBefore = true;
        }

        static RemovedComponentInfo removed_info(int triangles, double area, double volume, double largest, AxisAlignedBox3d bounds, RemovalReasons reason)
        {
            double thickness = area > 0 ? 2 * Math.Abs(volume) / area : 0;
            return new RemovedComponentInfo() { Triangles = triangles, Area = area, Volume = volume, Thickness = thickness, ThicknessUlps = thickness / ulp(largest), Bounds = bounds, Reason = reason,
                MeasuredArea = area, MeasuredVolume = volume, MeasuredThickness = thickness, MeasuredBefore = reason != RemovalReasons.NotMeasured };
        }

        // whether the edits changed the volume of the component by more than a factor 2, or its sign: exact, the volume sum of
        // the component now against the one measured before the edits (ExactPredicates.VolumeSumsDifferByMoreThan). A sum that
        // cannot be formed now (a coordinate not finite) counts as changed. The two sums are taken relative to different corners,
        // which does not matter: the component is closed, and DMesh3 keeps the triangles across every edge consistently
        // oriented, so the sum is the same for every reference point
        bool volume_changed(Before b, List<int> comp)
        {
            component_arrays(Mesh, comp, out double[] xyz, out int[] corners);
            if (ExactPredicates.TryVolumeSum6Exact(xyz, corners, out System.Numerics.BigInteger total, out int exponent) == false)
                return true;
            return ExactPredicates.VolumeSumsDifferByMoreThan(b.Total, b.Exponent, total, exponent, 1);
        }

        /// <summary>
        /// Whether a closed sheet has a numerically zero volume (#1067, #1191): its thickness 2 |V| / area is below the unit in the
        /// last place of its largest coordinate, decided exactly for the computed area. The rule is 2 |V| &lt; t with
        /// t = ulp(largest) * area, area the floating-point sum of the triangle areas (an exact area is a sum of square roots; the
        /// rule is defined with the computed one, so the same input gives the same answer, and the 2^k scales give it bit for bit),
        /// and |V| exact: 6 |V| = |S|, S the sum of the determinants relative to the first vertex of the component, exact
        /// (ExactPredicates.TryCompareAbsVolume6, whose filter is the proven bound of VolumeSign and which evaluates in integers
        /// where the filter cannot decide; |S| &lt; 3 t is compared exactly). The unproven floating-point margin
        /// (n + 16) u sum |pa-o||pb-o||pc-o| no longer decides a removal; it serves a keep shortcut only: a component whose
        /// computed volume exceeds the threshold by 8 times that margin is kept without the exact test (a speed measure for the
        /// many thick components; where it were wrong the sheet is kept, as before #1191). volume = the sum of the triple
        /// products (relative to a point of the component) over 6; tripleNorms = the sum of |pa-o| |pb-o| |pc-o| over the
        /// triangles. Not decided (a coordinate or t not finite, t zero or subnormal): false, the sheet stays. (The floor on t breaks the
        /// 2^k invariance only below t of 2^-1022, coordinates of about 1e-100 and smaller; such components are tiny and go as such.)
        /// </summary>
        internal static bool numerically_zero_volume(DMesh3 mesh, List<int> comp, double volume, double area, double largest, double tripleNorms, double ulps = 1)
        {
            // (ulps: a power of two, so ulps * ulp(largest) is exact; 1 for the rule of #1067, ResolutionUlps and ReportUlps for
            // those of #1216)
            return volume_below(mesh, comp, volume, tripleNorms, ulps * ulp(largest) * area);
        }

        /// <summary>
        /// whether a closed sheet is thinner than length: 2 |V| &lt; length * area, as numerically_zero_volume decides it (exact for the
        /// computed threshold; the 2^k scales give the same answer where length scales with them)
        /// </summary>
        internal static bool thinner_than(DMesh3 mesh, List<int> comp, double volume, double area, double tripleNorms, double length)
        {
            return volume_below(mesh, comp, volume, tripleNorms, length * area);
        }

        // 2 |V| < t, exactly for the given t (see numerically_zero_volume). The keep shortcut is a floating-point margin: the
        // computed volume is the sum of n terms a . (b x c) / 6 with a, b, c the corners minus a point of the component. To
        // first order in u = 2^-53: the three differences are off by u each (3 u |a||b||c|), the cross product by at most
        // 2 u (|b_i c_j| + |b_j c_i|) per component (below 4 u |b||c| in length), the dot product by 3 u |a||b x c|, the
        // division by u: below 11 u |a||b||c| / 6 per term; the sum of the n terms adds at most (n - 1) u times the sum of
        // their absolute values. Together below (n / 6 + 2) u sum |a||b||c| (the review of #1216 counted more coarsely:
        // (0.87 n + 8.7) u sum). The shortcut asks for 8 (n + 16) u sum, 9 times the coarser count or more. A first-order
        // count, not a formal proof; where it were wrong the answer is "not below": the sheet of #1067 stays, with
        // ResolutionUlps the component is judged by its defects and its volume, with the report thresholds a removal counts
        // as resolvable. All err to the side of keeping and of reporting
        static bool volume_below(DMesh3 mesh, List<int> comp, double volume, double tripleNorms, double t)
        {
            return volume_below(comp.Count, () => { component_arrays(mesh, comp, out double[] xyz, out int[] corners); return (xyz, corners); },
                volume, tripleNorms, t);
        }

        // volume_below for triangleCount triangles given as arrays (xyz: the positions, each once, in the order of their first corner;
        // corners: three indices into them per triangle, the first triangle's first corner the reference point), built only where the
        // floating-point filter does not decide
        static bool volume_below(int triangleCount, Func<(double[] xyz, int[] corners)> arrays, double volume, double tripleNorms, double t)
        {
            if (!(t >= ExactPredicates.MinNormal) || double.IsInfinity(t) || double.IsNaN(volume))
                return false;
            double margin = (triangleCount + 16) * 1.1102230246251565e-16 * tripleNorms;
            if (2 * (Math.Abs(volume) - 8 * margin) >= t)
                return false;
            var (xyz, corners) = arrays();
            return ExactPredicates.TryCompareAbsVolume6(xyz, corners, t, out int sign) && sign < 0;
        }

        /// <summary>
        /// numerically_zero_volume for a closed surface given as triangles over arrays (see volume_below): the same rule, the same sums
        /// (volume, area, largest, tripleNorms relative to the first corner of the first triangle), for a surface that is no component of a mesh
        /// (eg an open component of a mesh with its boundary loops capped, MeshRobustRepair.ProvenancePositions)
        /// </summary>
        internal static bool numerically_zero_volume(int triangleCount, Func<(double[] xyz, int[] corners)> arrays, double volume, double area,
            double largest, double tripleNorms, double ulps = 1)
        {
            return volume_below(triangleCount, arrays, volume, tripleNorms, ulps * ulp(largest) * area);
        }
    }
}
