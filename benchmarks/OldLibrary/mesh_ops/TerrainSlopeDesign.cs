// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using g3.CoreMathPort;

// TerrainSlopeDesign: this file holds the settings and results, the exact check of the triangles and one realization with its check (realize_and_check). Further parts of this class are in the TerrainSlopeDesign*.cs files beside it:
//   TerrainSlopeDesign.Compute.cs: the run (Compute), Direction Auto with its mixed composite, the checks of the outputs and the catch-line accuracy
//   TerrainSlopeDesign.Attempts.cs: the attempts and reruns of a run (realization modes, toe band, flip scale)
//   TerrainSlopeDesign.Build.cs: one build (frame, planes, domain, insertion) with the straight stretches, strips, fans and their reach
namespace gs
{
    /// <summary>
    /// One toe line with its slopes (docs/internal/design/TERRAIN.md 6). Values per segment end, so that a jump at a vertex is
    /// possible; in phase 1a the start and end value of a segment must be equal (one slope per segment).
    /// </summary>
    public class SlopeToe
    {
        /// <summary> Left / Right of the direction of travel for open toes, Inside / Outside for closed ones </summary>
        public enum Sides { Left, Right, Inside, Outside }

        /// <summary> the toe points; a closed toe does not repeat its first point </summary>
        public List<Vector3d> Points = new List<Vector3d>();
        public bool Closed;
        /// <summary> the side the slope is built on (required, never inferred) </summary>
        public Sides Side;
        /// <summary> per segment (segment i from point i to i + 1): the cut slope at its start and at its end; null = no cut </summary>
        public SlopeSpec[] CutStart, CutEnd;
        /// <summary> likewise for fill </summary>
        public SlopeSpec[] FillStart, FillEnd;

        public int SegmentCount { get { return Points == null ? 0 : (Closed ? Points.Count : Math.Max(0, Points.Count - 1)); } }

        /// <summary> one slope along the whole toe, for cut and fill (the simple standard) </summary>
        public static SlopeToe Constant(List<Vector3d> points, bool closed, Sides side, SlopeSpec slope)
        {
            var t = new SlopeToe() { Points = points, Closed = closed, Side = side };
            int n = t.SegmentCount;
            t.CutStart = Enumerable.Repeat(slope, n).ToArray();
            t.CutEnd = (SlopeSpec[])t.CutStart.Clone();
            t.FillStart = (SlopeSpec[])t.CutStart.Clone();
            t.FillEnd = (SlopeSpec[])t.CutStart.Clone();
            return t;
        }
    }

    /// <summary> a level line of the slope at a target height (TerrainSlopeDesign.TargetHeightLines) </summary>
    public class TargetHeightLine
    {
        public double Height;
        public List<Vector3d> Points = new List<Vector3d>();
        public bool Closed;

        /// <summary>
        /// the level lines of a TIN at height h: per triangle the segment between the crossings of its edges with z = h
        /// (a vertex at h counts as above, so each crossing is on an edge with one end below, and every triangle has none
        /// or two), the point on an edge interpolated once for both of its triangles; chained across shared edges, open
        /// lines (from boundary to boundary) first, then the closed ones; each line runs with the higher side on its left
        /// </summary>
        public static List<TargetHeightLine> LevelLines(DMesh3 m, double h)
        {
            var result = new List<TargetHeightLine>();
            if (!MathUtil.IsFinite(h)) return result;
            Func<int, bool> above = (v) => m.GetVertex(v).z >= h;
            var pointOf = new Dictionary<int, Vector3d>();
            Func<int, Vector3d> crossing = (e) => {
                Vector3d p;
                if (pointOf.TryGetValue(e, out p)) return p;
                Index2i ev = m.GetEdgeV(e);
                Vector3d a = m.GetVertex(ev.a), b = m.GetVertex(ev.b);
                if (ev.a > ev.b) { Vector3d t = a; a = b; b = t; }     // (the same for both triangles: from the lower id)
                // (an end exactly at h is the point itself: one of the two ends is below, the other at h or above)
                if (a.z == h) p = new Vector3d(a.x, a.y, h);
                else if (b.z == h) p = new Vector3d(b.x, b.y, h);
                else {
                    double s = (h - a.z) / (b.z - a.z);
                    p = new Vector3d(a.x + s * (b.x - a.x), a.y + s * (b.y - a.y), h);
                }
                pointOf[e] = p;
                return p;
            };
            // per triangle: the directed segment (from edge, to edge), the higher side on the left
            var next = new Dictionary<int, int>();     // from edge -> to edge
            var hasIn = new HashSet<int>();
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t), te = m.GetTriEdges(t);
                int[] v = { tv.a, tv.b, tv.c }, e = { te.a, te.b, te.c };
                // (counter-clockwise in XY: the edges e[i] = (v[i], v[i+1]))
                if (ExactPredicates.Orient2d(m.GetVertex(v[0]).xy, m.GetVertex(v[1]).xy, m.GetVertex(v[2]).xy) < 0) {
                    v = new[] { tv.a, tv.c, tv.b }; e = new[] { te.c, te.b, te.a };
                }
                int from = -1, to = -1;
                for (int i = 0; i < 3; ++i) {
                    bool a0 = above(v[i]), a1 = above(v[(i + 1) % 3]);
                    // (walking counter-clockwise: entering the higher side's region on the left when the edge goes up)
                    if (a0 == false && a1) to = e[i];
                    else if (a0 && a1 == false) from = e[i];
                }
                if (from < 0 || to < 0) continue;
                next[from] = to;
                hasIn.Add(to);
            }
            var starts = next.Keys.Where(k => hasIn.Contains(k) == false).OrderBy(k => k).ToList();
            var used = new HashSet<int>();
            Action<int, bool> walk = (e0, closed) => {
                var line = new TargetHeightLine() { Height = h, Closed = closed };
                int e = e0;
                line.Points.Add(crossing(e));
                while (next.ContainsKey(e) && used.Add(e)) {
                    e = next[e];
                    if (closed && e == e0) break;
                    Vector3d q = crossing(e);
                    // (two crossings at one vertex at h: one point)
                    if (q != line.Points[line.Points.Count - 1]) line.Points.Add(q);
                }
                if (closed && line.Points.Count > 1 && line.Points[0] == line.Points[line.Points.Count - 1]) line.Points.RemoveAt(line.Points.Count - 1);
                result.Add(line);
            };
            foreach (int s0 in starts) walk(s0, false);
            foreach (int k in next.Keys.OrderBy(k => k).ToList())
                if (used.Contains(k) == false) walk(k, true);
            return result;
        }
    }

    /// <summary> a part of the terrain beyond the slope that a design leaves as it is (TerrainSlopeDesign.TerrainPockets) </summary>
    public class TerrainPocket
    {
        /// <summary> a hollow below the fill's slope; false: a rise above the cut's slope </summary>
        public bool Fill;
        /// <summary> on the terrain, where it is furthest beyond the slope </summary>
        public Vector3d Point;
        /// <summary> between the slope surface and the terrain, and its area in plan (approximate) </summary>
        public double Volume, PlanArea;
        /// <summary> how far the terrain between the pocket and the design's work is short of the slope, at the best place (0 to Tolerance) </summary>
        public double StripHeight;
    }

    /// <summary>
    /// A toe piece: the stable reference of the slope triangles that it supports (the group id of a triangle in
    /// TerrainSlopeDesign.SlopeSurface is the index of its piece).
    /// </summary>
    public class SlopePiece
    {
        public int Toe, Segment;
        /// <summary> the toe points at the ends of the piece, as specified </summary>
        public Vector3d P0, P1;
        public SlopeSpec Spec;
        /// <summary> what the piece's triangles are: a toe's slope, a ramp's road, or the wall above a ramp's road </summary>
        public enum Kinds { Slope, Road, RampWall }
        /// <summary>
        /// Slope: a toe segment (Toe, Segment, P0, P1). Road and RampWall (TerrainSlopeDesign.Ramps): Ramp, Segment is
        /// the path segment (or the path vertex of a bend, Bend), P0, P1 its ends at the road's heights, Toe the ramp's
        /// toe; Spec the ramp's Grade (Road) or the wall's slope (RampWall)
        /// </summary>
        public Kinds Kind = Kinds.Slope;
        public int Ramp = -1;
        public bool Bend;
        /// <summary> Cut or Fill: the run of the piece (both in a mixed run, Direction Auto) </summary>
        public TerrainSlopeDesign.Directions Direction = TerrainSlopeDesign.Directions.Cut;
        /// <summary>
        /// with a terrain: the volume between the terrain and this piece's slope over the region (cut: excavated; fill:
        /// filled), the region's plan area and its area on the slope surface (TERRAIN.md 5.7)
        /// </summary>
        public double Volume, PlanArea, SlopeArea;
    }

    /// <summary>
    /// Slope surface (Böschung) from toe lines, as the lower envelope of the slope cones with apexes on the toe (cut;
    /// the upper envelope of the falling cones for fill): docs/internal/design/TERRAIN.md, phase 1a
    /// (docs/design/TERRAIN_1A_PLAN.md). Mode: cone envelope (R1). Without a terrain the surface is built up to
    /// HeightLimit (cut) or down to it (fill); it ends at HeightLimit - UsedToeLowering (+ for fill), never beyond
    /// HeightLimit (the whole map is lowered by the toe lowering, the cap with it, so its lines stay). With a terrain (phase 1b) the catch lines
    /// and the composite follow.
    ///
    /// Never steeper than specified: every triangle of SlopeSurface is checked exactly, on its stored doubles, before
    /// Compute returns true: it is not steeper than the spec of the toe piece it is attributed to (its group id), and its
    /// plane lies on or below both end points of that piece (cut; on or above for fill), so it lies below every slope cone
    /// of the piece (Slope.IsSupportedBy; for fill on the triangle and the toe points mirrored by z -> -z). Compute never
    /// returns a violating triangle: it fails with SlopeViolation and ProblemTriangles. The guarantee holds for the doubles
    /// in memory; an export must write them with round-trip formatting.
    ///
    /// Conservative: the surface lies at most Tolerance below the exact cone envelope (cut). The toe vertices of the
    /// output lie UsedToeLowering below the specified toe (cut; above for fill): the margin the exact check of the
    /// support needs, measured on the output (1e-6 m at UTM in the tests, 3e-10 m near the origin), at most about
    /// 1.1 x SlopeMargin x slope x reach.
    /// </summary>
    public partial class TerrainSlopeDesign
    {
        public enum Directions { Auto, Cut, Fill }
        public enum Statuses
        {
            Success,
            /// <summary> a toe, a slope or a parameter is invalid: Message, ToeProblems </summary>
            InvalidInput,
            /// <summary> not implemented: a slope that changes continuously along a segment </summary>
            NotImplemented,
            /// <summary> a toe segment rises (or falls) at least as steeply as its slope: ToeProblems </summary>
            ToeSteeperThanSlope,
            /// <summary> the cone of another part of the toe passes below a toe segment by more than Tolerance: ToeProblems </summary>
            ToeUndercut,
            /// <summary> the exact check failed on ProblemTriangles (never a violating result) </summary>
            SlopeViolation,
            /// <summary>
            /// the slope does not reach the terrain within its footprint (or below a given HeightLimit): the results are
            /// kept, but partial (IsComplete = false); the catch lines that end there say so
            /// </summary>
            NoDaylight,
            /// <summary> the terrain is not a height field: triangles degenerate in XY, or overlapping in XY under the slope surface </summary>
            NotHeightField,
            /// <summary>
            /// the composite could not be built (Message): SlopeSurface and CatchLines are kept and complete, Composite and
            /// SlopeRegion are null. Also a result whose composite (for Replacement: the terrain with it in place) has a bowtie
            /// vertex farther than Tolerance from the toes and not in the terrain (in the surface: Failed). SlopeRegion and
            /// Replacement by themselves may touch themselves in a point
            /// </summary>
            CompositeFailed,
            Cancelled,
            /// <summary> an internal error (Message); no result </summary>
            Failed,
            /// <summary>
            /// RequiredCatchLineAccuracy is not reached, also with a smaller Tolerance (TerrainVerticalUncertainty or a
            /// tangential contact alone exceeds it): CatchLines are kept with their uncertainties, the rest is not returned
            /// </summary>
            CatchLineAccuracyNotReached,
            /// <summary>
            /// Direction Auto: the fill surface rises above a toe segment by more than Tolerance (the mirror of ToeUndercut;
            /// with it the fill surface would pass above the cut surface, TERRAIN.md appendix A): ToeProblems
            /// </summary>
            ToeOvertopped,
            /// <summary>
            /// a ramp is not on the wall (TERRAIN_RAMPS.md): its road needs fill, or the crest {S_lo = Z_R} comes closer
            /// than Width to its outer edge, so the road is narrower than Width: RampProblems (ramp, path segment)
            /// </summary>
            RampNotOnWall
        }

        // inputs
        public List<SlopeToe> Toes = new List<SlopeToe>();
        /// <summary>
        /// optional: the terrain (a TIN, height field). With it the catch lines are computed (TERRAIN.md 5.5), and
        /// HeightLimit may be NaN: cut then builds up to the highest terrain near the toe, raised while the slope
        /// reaches it, at most to the terrain's highest vertex (fill: down to its lowest). Only the terrain within the
        /// box of the slope surface must be a height field (else NotHeightField); outside it the composite copies the
        /// terrain as given (but an overlap of a cut terrain triangle, which can reach beyond that box, with one outside
        /// it is found by the composite's check: CompositeFailed)
        /// </summary>
        public DMesh3 Terrain;
        /// <summary> with Terrain: also build SlopeRegion and Composite (or Replacement) </summary>
        public bool BuildComposite = false;
        /// <summary> the output of BuildComposite: the whole changed terrain, or only the part that replaces terrain triangles </summary>
        public enum CompositeKinds
        {
            /// <summary> Composite: the whole terrain with the region replaced </summary>
            Full,
            /// <summary>
            /// Replacement: only the replaced part (SlopeRegion and the pieces of the cut and split terrain triangles), with
            /// ReplacedTerrainTriangles and CompositeTerrainVertices to join it to the rest of the terrain; much less
            /// output than Full on a large terrain
            /// </summary>
            Replacement
        }
        /// <summary> with BuildComposite: Full (default) or Replacement </summary>
        public CompositeKinds CompositeKind = CompositeKinds.Full;
        public Directions Direction = Directions.Cut;
        /// <summary>
        /// required without Terrain: cut builds the slope up to this height, fill down to it (it ends UsedToeLowering
        /// below it, for fill above)
        /// </summary>
        public double HeightLimit = double.NaN;
        /// <summary>
        /// required: the largest vertical deviation below the exact cone envelope (data units). With a Terrain and
        /// BuildComposite, the composite is within Tolerance of the clamp of the terrain and the envelope
        /// (max(S_fill, min(T, S_cut))) except within m of the steps at the toe, the lateral limits and the cap, whose
        /// position shifts by m: m is the largest move of a catch point, below 2 UsedMinFeatureSize in a single run (a snap,
        /// then a merge; with
        /// Direction Auto, the snap at a toe crossing adds up to max(UsedMinFeatureSize, 1e-4 x the toes' size)); a
        /// composite that cannot be certified so fails with SlopeViolation (docs/internal/design/TERRAIN.md 5.5)
        /// </summary>
        public double Tolerance = double.NaN;
        /// <summary> the relative slope margin δ: the planes are built with slope s (1 - δ); raised if the check needs it </summary>
        public double SlopeMargin = 1e-6;
        /// <summary>
        /// the largest number of cone tangent planes per turn (2 pi / FacetAngle), in [16, 4096]. A Tolerance whose facet share
        /// needs more is refused with InvalidInput, and the message names a Tolerance from which the facets fit. The planar map's
        /// insertion grows faster than linearly in the number of facets (#808: a 48-gon toe of 150 m, 130 m high, takes 8 s at
        /// 256 facets and 27 s at 512; a 7-gon of 11 m takes 39 s at 1089), so the default bounds the run time; a larger
        /// value allows a smaller Tolerance at that cost (docs/internal/design/TERRAIN.md 5.1)
        /// </summary>
        public int MaxFanDirections = 512;
        /// <summary> with a terrain: its vertical uncertainty (data units, default 0), part of the catch line's uncertainty </summary>
        public double TerrainVerticalUncertainty = 0;
        /// <summary>
        /// with a terrain: catch-line segments whose horizontal uncertainty exceeds it are reported (IllConditionedCatchLine);
        /// default: none (an application might use 0.1 m)
        /// </summary>
        public double CatchLineWarningThreshold = double.PositiveInfinity;
        /// <summary>
        /// with a terrain: the horizontal accuracy every catch-line segment must have (NaN: none), checked against the proven
        /// bound CatchLine.ProvenUncertainty (since 2026-11-13; before, the local estimate Uncertainty), and no part of the
        /// band without a segment (CatchLineBandWithoutLine). Reached by a smaller
        /// Tolerance (UsedTolerance; the whole design again, at most three times: Attempts, PhaseSeconds and the
        /// statistics count all rounds; a smaller Tolerance refused for MaxFanDirections is replaced in its round by the one its
        /// message names, if that is still smaller), else CatchLineAccuracyNotReached (also when a smaller Tolerance fails)
        /// </summary>
        public double RequiredCatchLineAccuracy = double.NaN;
        /// <summary>
        /// optional: heights at which the level lines of the slope are returned (TargetHeightLines; the hook for berms,
        /// TERRAIN.md 10)
        /// </summary>
        public List<double> TargetHeights;
        public Func<bool> CancelF = () => false;

        // outputs
        public Statuses Status;
        /// <summary>
        /// what kind of result Status is (TERRAIN.md 5.6), so that "not supported by the phase 1 method" is never taken
        /// for "geometrically impossible"
        /// </summary>
        public enum StatusKinds
        {
            /// <summary> Success, or NoDaylight (a partial result, IsComplete = false; not a failure) </summary>
            None,
            /// <summary> InvalidInput, NotHeightField: the input is wrong </summary>
            InvalidInput,
            /// <summary>
            /// the phase 1 method (Euclidean cone envelope) cannot handle this design, which is not a proof that it is
            /// impossible: NotImplemented; ToeUndercut where the cone that causes it reaches the toe through the design area
            /// </summary>
            UnsupportedByMethod,
            /// <summary>
            /// no surface meets the specification, in any mode: ToeSteeperThanSlope; ToeUndercut where the path from the
            /// causing part of the toe runs outside the design area, on the slope side
            /// </summary>
            GeometricallyInfeasible,
            /// <summary> the computation could not certify its own result: SlopeViolation, CatchLineAccuracyNotReached </summary>
            NotCertified,
            /// <summary> an internal error: Failed, CompositeFailed </summary>
            Internal,
            Cancelled
        }
        /// <summary> the kind of Status </summary>
        public StatusKinds StatusKind;
        public string Message = "";
        /// <summary> the slope triangles; group id = index into Pieces. Null if Compute failed </summary>
        public DMesh3 SlopeSurface;
        public List<SlopePiece> Pieces = new List<SlopePiece>();
        /// <summary>
        /// with Terrain: where the slope meets the terrain, on the slope surface (closed, or with end reasons). With a
        /// composite, the edges its slope part and the terrain share, on their vertices; without one (BuildComposite false,
        /// CompositeFailed) before the composite's merge of points nearer than UsedMinFeatureSize
        /// </summary>
        public List<CatchLine> CatchLines = new List<CatchLine>();
        /// <summary>
        /// with Terrain and BuildComposite: the slope surface clipped to the region it excavates (cut) or fills, every
        /// triangle checked exactly against its piece (group id = index into Pieces)
        /// </summary>
        public DMesh3 SlopeRegion;
        /// <summary>
        /// with Terrain and BuildComposite: the terrain with the region replaced by SlopeRegion. Joined through shared
        /// vertices along the catch lines; the slope ends at the lowered toe (z - UsedToeLowering), with a step to the
        /// terrain there and at the lateral limits, where the caller's design goes. With Direction Auto, the cut and the
        /// fill share one vertex where the terrain crosses the toe; in SlopeRegion each has its own there, by about their two
        /// toe lowerings apart in height. The triangles at such a vertex are checked for steepness, but their planes can pass the
        /// toe's ends on the wrong side, up to 2.0e-4 m in measured designs, without a bound; those of SlopeRegion do not
        /// </summary>
        public DMesh3 Composite;
        /// <summary>
        /// with Terrain, BuildComposite and CompositeKind Replacement (else null): the part of the composite that replaces
        /// the terrain triangles ReplacedTerrainTriangles. Together with the other terrain triangles, joined at the
        /// vertices that CompositeTerrainVertices names, it is the Full composite (the same triangles and vertex positions)
        /// </summary>
        public DMesh3 Replacement;
        /// <summary>
        /// with BuildComposite: the terrain triangles that the composite replaces (cut by the region, or split at the nodes
        /// that a cut neighbour has on their shared edge), sorted
        /// </summary>
        public List<int> ReplacedTerrainTriangles = new List<int>();
        /// <summary>
        /// with BuildComposite: per vertex of Composite or Replacement, the terrain vertex at its position, or -1 (one per
        /// position: of terrain vertices that share a position, an unwelded TIN, one is named; TerrainCompositeVertices
        /// names all)
        /// </summary>
        public int[] CompositeTerrainVertices;
        /// <summary>
        /// with BuildComposite: per terrain vertex, the vertex of Composite or Replacement at its position, or -1. Joining
        /// Replacement with the terrain triangles not replaced: a vertex of them is this vertex where it is not -1
        /// </summary>
        public int[] TerrainCompositeVertices;
        /// <summary>
        /// with a terrain: the volume between the terrain and the slope surface over the region (cut: the terrain above
        /// the slope, excavated; fill: the slope above the terrain, filled), its plan area and its area on the slope
        /// surface; the sums of Pieces (TERRAIN.md 5.7). Integrated on the overlay, in doubles; the region inside the toe
        /// (the caller's design) is not included
        /// </summary>
        public double Volume, PlanArea, SlopeArea;
        /// <summary>
        /// with a terrain: the cut and the fill part of Volume and PlanArea (Direction Auto both, else the one of Direction;
        /// TERRAIN.md 7)
        /// </summary>
        public double CutVolume, FillVolume, CutArea, FillArea;
        /// <summary> the catch-line segments (line, segment) whose uncertainty exceeds CatchLineWarningThreshold </summary>
        public List<Index2i> IllConditionedCatchLine = new List<Index2i>();
        /// <summary> the catch-line segments (line, segment) where the slope and the terrain coincide (tangential or planar contact) </summary>
        public List<Index2i> TangentialContact = new List<Index2i>();
        /// <summary>
        /// with Terrain: terrain next to the toe that the design leaves as it is although it is beyond the slope surface.
        /// The cut (fill) is what an edge of the terrain above (below) the slope joins to the toe; a wall that the toe
        /// only reaches at a point, or behind a strip at the toe's height, is not part of it (TERRAIN.md 5.5). One point
        /// per connected part that comes within Tolerance of the toe in XY and is more than Tolerance beyond the slope:
        /// on the terrain, where it is furthest beyond. Empty for most designs; not empty means the result has a step
        /// steeper than specified there, although Status is Success; Message says so too
        /// </summary>
        public List<Vector3d> TerrainLeftAtToe = new List<Vector3d>();
        /// <summary>
        /// with Terrain: hollows (fill) and rises (cut) further out that the design leaves as they are, although only a strip of terrain
        /// at most Tolerance short of the slope separates them from its work, eg a hollow behind a ridge some mm above the slope. The slope
        /// ends where it first meets the terrain, so the result is right, but a slope moved by its own Tolerance would work them. Only
        /// pockets more than Tolerance beyond the slope, without those in TerrainLeftAtToe. Message says so too
        /// </summary>
        public List<TerrainPocket> TerrainPockets = new List<TerrainPocket>();
        /// <summary>
        /// several toes: (a, b) where the slope of toe a runs across the open toe b onto its design side; Message names them too.
        /// An open toe does not say how far its design side goes, so the slope is built there as if toe b were not there. (A closed
        /// toe stops every slope.) With Terrain only where that slope is worked, else wherever it lies
        /// </summary>
        public List<Index2i> SlopesAcrossToes = new List<Index2i>();
        /// <summary>
        /// the places (boxes in XY) where the slope surface and the terrain come within the band of the proven catch-line
        /// bound (TERRAIN.md 5.5) without a computed catch-line segment nearby: a possible contact away from the computed
        /// line, eg a grazing contact. Not part of any segment's ProvenUncertainty; with a RequiredCatchLineAccuracy they
        /// count as not reached
        /// </summary>
        public List<AxisAlignedBox2d> CatchLineBandWithoutLine = new List<AxisAlignedBox2d>();
        /// <summary>
        /// the level lines of the slope at TargetHeights: of SlopeRegion where it is built (the slope as it is in the
        /// composite), else of SlopeSurface. Per height in the order given, polylines in the plane z = height, closed where
        /// they close, open where the slope ends (at a catch line, a lateral limit or the toe)
        /// </summary>
        public List<TargetHeightLine> TargetHeightLines = new List<TargetHeightLine>();
        /// <summary> the Tolerance used: Tolerance, or smaller to reach RequiredCatchLineAccuracy </summary>
        public double UsedTolerance;
        /// <summary> false if the results are partial (NoDaylight) or missing </summary>
        public bool IsComplete;
        /// <summary> (toe, segment) of the problems of InvalidInput, ToeSteeperThanSlope, ToeUndercut </summary>
        public List<Index2i> ToeProblems = new List<Index2i>();
        /// <summary>
        /// SlopeViolation: the failing triangles of the last attempt (ids of the slope surface of that attempt or, if
        /// the composite's slope triangles failed, of its SlopeRegion; neither is returned); empty if the composite's
        /// certificate failed (the Message names the catch point)
        /// </summary>
        public List<int> ProblemTriangles = new List<int>();
        /// <summary>
        /// the attempts that ended in an exception of the composite's build (its type and message, with the attempt's number and margin): such an
        /// attempt counts as failed, the margin is raised and the next one runs; empty if none did. If every attempt fails the status is CompositeFailed
        /// and the Message names these too
        /// </summary>
        public List<string> AttemptFailures = new List<string>();
        string composeThrown;
        /// <summary>
        /// output: the extent of the design over the resolution of its coordinates: the diagonal of the toes' XY box divided by the ulp of the
        /// largest |x| or |y| of the toes and the terrain, as the run saw them (with LocalFrame the local ones). It is unchanged by a scaling by 2^k.
        /// From about 1e10 down the run needs more than one attempt (2 from about 5e9, 3 from about 1e9) and below about 1e8 it does not succeed in
        /// the input's frame; the Message then names LocalFrame. NaN: no toe point
        /// </summary>
        public double CoordinateRatio = double.NaN;

        /// <summary> the ratio below which a run that needed more than one attempt, or failed, says so in its Message (see CoordinateRatio) </summary>
        internal const double CoordinateRatioNote = 1e10;

        /// <summary> CoordinateRatio of the current inputs (NaN: no toe point or a non-finite coordinate) </summary>
        internal double ComputeCoordinateRatio()
        {
            if (Toes == null) return double.NaN;
            var box = AxisAlignedBox2d.Empty;
            double maxAbs = 0;
            bool any = false;
            foreach (SlopeToe t in Toes) {
                if (t == null || t.Points == null) continue;
                foreach (Vector3d p in t.Points) {
                    if (MathUtil.IsFinite(p.x) == false || MathUtil.IsFinite(p.y) == false) return double.NaN;
                    box.Contain(p.xy); any = true;
                    maxAbs = Math.Max(maxAbs, Math.Max(Math.Abs(p.x), Math.Abs(p.y)));
                }
            }
            if (any == false) return double.NaN;
            if (Terrain != null)
                foreach (int v in Terrain.VertexIndices()) {
                    Vector3d p = Terrain.GetVertex(v);
                    if (MathUtil.IsFinite(p.x) && MathUtil.IsFinite(p.y)) maxAbs = Math.Max(maxAbs, Math.Max(Math.Abs(p.x), Math.Abs(p.y)));
                }
            // (the ulp of maxAbs: the gap to the next double)
            double ulp = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(maxAbs) + 1) - maxAbs;
            return box.DiagonalLength / ulp;
        }
        /// <summary>
        /// an upper bound of slope / spec slope over the triangles, at most 1 on success: the double ratio rounded up
        /// where an exact check confirms it, else 1 (needles, whose double ratio is unreliable, are proven by the
        /// exact check against the spec only)
        /// </summary>
        public double MaxSlopeRatio;
        public double UsedSlopeMargin, UsedToeLowering, UsedMinFeatureSize;
        /// <summary> the angle between neighbouring cone tangent planes (radians) </summary>
        public double FacetAngle;
        /// <summary>
        /// diagnostics: seconds per phase (planes, domain, insert, simplify, realize, check; summed over the builds),
        /// the builds (more than 1 if the check raised a margin), the predicate calls of the kernel, those that needed
        /// its exact stage, and the constructions (vertex positions and heights, all exact)
        /// </summary>
        public Dictionary<string, double> PhaseSeconds = new Dictionary<string, double>();
        public int Attempts;
        /// <summary> diagnostics: the realizations (more than the builds if the measured toe lowering was raised) </summary>
        public int Realizations;
        public long PredicateCalls, ExactFallbacks, ExactConstructions;

        // ---------------------------------------------------------------- inputs

        internal sealed class InPiece
        {
            public int Toe, Segment;
            public Vector3d A, B;          // specified toe points (mirrored for fill)
            public Vector3d A1, B1;        // lowered by λ
            public SlopeSpec Spec;
            public double S, Sb;           // S of the spec, the built slope
            public List<int> Strip = new List<int>();
            public List<int> FanA = new List<int>(), FanB = new List<int>();
            public List<double> AngA = new List<double>(), AngB = new List<double>();
            public double Slb;             // lower bound of the gradient along any direction away from the piece
            public Vector3d RunA, RunB;    // the ends of the straight stretch of the toe with this piece (else A and B), see straight_runs
            public double DropA, DropB;    // the apexes A1, B1 below A, B: inside a stretch, so that none is above its strip planes
            public double RunDrop;         // the largest of them in the stretch
            public bool RunLowered;        // no side of another slope is next to the stretch, see make_strips
            public int SlopeSide;          // 1: the slope is on the left of the toe, -1: on the right
            public AxisAlignedBox2d Reach;
            // ramps (TERRAIN_RAMPS.md): 0 a toe piece, 1 a ramp's road part, 2 its wall part (the next piece after its road)
            public int Kind;
            public int Ramp = -1;
            public bool Bend;
            // the points the check supports a triangle by: null for a toe piece (A and B), the polygon's corners for a ramp's
            // wall; a ramp's road: the three points of its plane (each vertex of a road triangle on or below the road plane)
            public Vector3d[] Support;
            public RampUnit Unit;          // a road piece: its polygon and planes (per build)
        }

        // the exact check of one triangle of a piece (TERRAIN.md 5.4): not steeper than its spec, counter-clockwise, and
        // its plane on or below the piece's support points (its toe ends; a ramp part's polygon corners)
        internal static void check_piece(InPiece pc, Vector3d a, Vector3d b, Vector3d c, out bool slopeOk, out bool supportOk)
        {
            slopeOk = ExactPredicates.Orient2d(a.xy, b.xy, c.xy) > 0 && Slope.IsNotSteeper(a, b, c, pc.Spec);
            if (pc.Support == null) {
                supportOk = Slope.IsPlaneOnOrBelow(a, b, c, pc.A) && Slope.IsPlaneOnOrBelow(a, b, c, pc.B);
                return;
            }
            supportOk = true;
            if (pc.Kind == 1) {
                // (a road triangle lies on or below the road plane if its vertices do: both are planes)
                Vector3d p = pc.Support[0], q = pc.Support[1], r = pc.Support[2];
                int o2 = ExactPredicates.Orient2d(p.xy, q.xy, r.xy);
                foreach (Vector3d v in new[] { a, b, c })
                    if (ExactPredicates.Orient3d(p, q, r, v) * o2 > 0) { supportOk = false; return; }
                return;
            }
            foreach (Vector3d p in pc.Support)
                if (Slope.IsPlaneOnOrBelow(a, b, c, p) == false) { supportOk = false; return; }
        }

        static double piece_excess(InPiece pc, Vector3d a, Vector3d b, Vector3d c)
        {
            if (pc.Support == null) return Math.Max(plane_excess(a, b, c, pc.A), plane_excess(a, b, c, pc.B));
            double m = 0;
            if (pc.Kind == 1) {
                Vector3d p = pc.Support[0], q = pc.Support[1], r = pc.Support[2];
                foreach (Vector3d v in new[] { a, b, c }) m = Math.Max(m, vertex_excess(p, q, r, v));
                return m;
            }
            foreach (Vector3d p in pc.Support) m = Math.Max(m, plane_excess(a, b, c, p));
            return m;
        }

        // the last successful build's overlay and pieces (a mixed run builds its composite from those of its two runs)
        internal SlopeTerrainOverlay lastOverlay;
        // the terrain part of this run's last overlay, for the next one
        SlopeTerrainOverlay.TerrainUnder terrainUnder;
        /// <summary> diagnostics: the overlays of the last Compute that took over the terrain part of the one before </summary>
        internal int TerrainReuses;
        /// <summary> diagnostics: the realizations of the last Compute whose catch lines and volumes were measured (not those whose region failed) </summary>
        internal int Measured;
        List<InPiece> lastPieces;

        // the scale F of the flip share in a rerun of attempts() (1: the share of the realization), the largest bound of a flip that
        // the last build refused for exceeding the share (0: none), and the base share FlipShare of that build
        double flipScale = 1, lastRefusedBound, lastBaseFlipShare = 1;
        /// <summary> tests: the last flip share scale a rerun of attempts() tried (1: no rerun) </summary>
        internal double UsedFlipScale = 1;
        /// <summary> tests: multiplies the scale of a rerun in the budgets (not in its name), to make the budget refuse it </summary>
        internal double FlipScaleTestFactor = 1;
        /// <summary> tests: multiplies the refused bound over the share that sets the scale of a rerun (to reach the cap) </summary>
        internal double FlipRatioTestFactor = 1;
        internal static readonly double MaxFlipScale = CoreMath.Ldexp(1, MaxFlipScaleLog2);

        /// <summary> tests: build the map again for every new toe lowering instead of realizing it again </summary>
        internal bool RebuildForEachLowering;
        /// <summary> tests: reuse the simplified SlopeMap across realizationMode reruns inside one attempts_modes call (default true) </summary>
        internal bool EnableModeMapCache = true;
        /// <summary> tests: number of simplified SlopeMap cache hits across realizationMode reruns in the last Compute </summary>
        internal int ModeMapCacheHits;
        /// <summary> tests: internal exact XY origin shift in ExactSlopeKernel (docs/internal/design/TERRAIN.md 5.8; default true) </summary>
        internal bool EnableKernelOriginShift = true;
        /// <summary> tests: the internal exact XY origin used by ExactSlopeKernel on the last build ((0, 0) when unshifted) </summary>
        internal Vector2d UsedKernelOrigin;
        /// <summary> tests: the order in which the pieces are inserted (a permutation of 0 .. n-1), instead of the seeded shuffle </summary>
        internal Func<int, int[]> InsertionOrder;
        internal ulong InsertionSeed = 0x5EED5EEDUL;
        /// <summary>
        /// tests: merge the faces of one label during insertion (SlopeMap.Compact after each piece; default), and filter the planes of
        /// each part of a face by its sector (SlopeMap.PartSectors; default). False: the earlier construction, which gives the same
        /// output (docs/internal/design/SLOPE_ENVELOPE_CANONICAL.md)
        /// </summary>
        internal bool CompactDuringInsert = true;
        internal bool PartSectors = true;
        /// <summary> tests: SlopeMap.NoPrefilters (the reference labels) </summary>
        internal bool NoPrefilters;
        /// <summary> tests: every segment of a toe keeps its own planes (for designs whose needles the repairs are tested on) </summary>
        internal bool NoStraightRuns;
        /// <summary> tests: called with each build's map after Simplify, and after each piece's insertion </summary>
        internal Action<SlopeMap> AfterSimplify, AfterInsert;
        /// <summary> tests: insert every piece again after Simplify (timed, ReinsertSeconds / ReinsertSplits), then Simplify again </summary>
        internal bool ReinsertAfterSimplify;
        internal double ReinsertSeconds;
        internal long ReinsertSplits, InsertSplits;
        /// <summary> tests: the most rays a build's Simplify cut (reflex corners of the label components) </summary>
        internal int RayCount;
        /// <summary> tests: check each build's map after Simplify (SlopeMap.CanonicalProblem; the first problem, "" if none) </summary>
        internal bool CheckCanonical;
        internal string CanonicalProblem = "";
        /// <summary> tests: the undercut causes of the last build (one per undercut segment, the first in OrderedFaces) </summary>
        internal List<SlopeMap.UndercutCause> UndercutCauses = new List<SlopeMap.UndercutCause>();

        // one realization at the lowering λ, its exact check, and (with a terrain) the overlay and the composite
        Statuses realize_and_check(SlopeMap map, ExactSlopeKernel kernel, int cap, List<InPiece> pieces, bool fill, double lambda,
                                   double lambdaBound, Func<int, double> repairLambda, double flipShare, double minFeature, double mergeRadius,
                                   double bandRadius, Func<double, int, double> bandRepairLambda, BuildResult br, Action<string> phase,
                                   CollapseRecord collapsesMade, double flipExtra)
        {
            checkCancel();
            lastRefusedBound = 0;
            DMesh3 mesh;
            List<int> bad = br.Bad;
            long p0 = kernel.PredicateCalls, x0 = kernel.ExactPredicates, c0 = kernel.ExactConstructions;
            Action count = () => {
                PredicateCalls += kernel.PredicateCalls - p0; ExactFallbacks += kernel.ExactPredicates - x0; ExactConstructions += kernel.ExactConstructions - c0;
                p0 = kernel.PredicateCalls; x0 = kernel.ExactPredicates; c0 = kernel.ExactConstructions;
            };
            // (positions within a few ulps are one vertex: clusters of near-degenerate crossings that the collapse
            // below cannot always resolve; larger distances are left to it, which keeps the cells)
            // (merging needs the lowering mergeLambda; without room for it under the bound, or if the merge makes the
            // mesh non-manifold, the realization runs without it and the check decides)
            // (the merge and the needle flips each move the surface off S̃ by at most 2 sMax (r + e_xy) upwards, which the
            // lowering must cover, see RepairLambda: both only where both together fit under λ's bound)
            bool mayMerge = MayMerge(repairLambda(2), flipExtra, lambdaBound), strictOnly = false;
            bool mergedWithin = mayMerge;
            // (#1539: where neither realization is manifold, the same two with strict rounding, which drops the slivers that
            // the rounding turned over or laid over a neighbour)
            var attempts = new List<int[]>();      // (merge, strict, zip)
            if (realizationMode == 0) {
                if (mayMerge) attempts.Add(new[] { 1, 0, 0 });
                attempts.Add(new[] { 0, 0, 0 });
            }
            if (realizationMode <= 1) {
                if (mayMerge) attempts.Add(new[] { 1, 1, 0 });
                attempts.Add(new[] { 0, 1, 0 });
            }
            if (mayMerge) attempts.Add(new[] { 1, 1, 1 });
            attempts.Add(new[] { 0, 1, 1 });
            mesh = null;
            for (int attempt = 0; mesh == null; ++attempt) {
                bool merge = attempts[attempt][0] == 1, strict = attempts[attempt][1] == 1, zip = attempts[attempt][2] == 1;
                strictOnly = strict && zip == false;
                try {
                    mesh = map.Realize(cap, fill, merge ? mergeRadius : 0, lambda, strict, zip);
                } catch (SlopeMap.NonManifoldRealization) when (attempt + 1 < attempts.Count) {
                    continue;
                }
                if (merge == false && mayMerge) { map.MergedCount = 0; mergedWithin = false; }
            }
            // (the collapses decided on the build's first realization, made again on the later ones: TERRAIN.md 5.4)
            if (collapsesMade.Made == null) {
                collapsesMade.Made = new List<Vector2d[]>();
                SlopeMap.CollapseShortEdges(mesh, map.OutLabels, map.OnBarrier, minFeature, collapsesMade.Made, map.HeightOf(mesh, lambda, fill), map.BarriersAt, 1e-4 * Tolerance);
            } else {
                SlopeMap.ReplayCollapses(mesh, collapsesMade.Made, map.HeightOf(mesh, lambda, fill));
            }
            // (a kept end stands for the removed one: it is on the barriers of both, or the edge along a toe whose end went would be no toe edge)
            map.JoinBarriers(collapsesMade.Made);
            // (the targeted merge of the band, TERRAIN.md 5.4: the short edges of failing needles with different plane
            // sets, chains included, every position moved by at most the band radius; decided anew on each realization,
            // as which triangles fail depends on λ and δ, and the lowering need below is this realization's)
            // (only with the merge within r made, a band beyond r, and where an edge's triangle fails the exact checks)
            double bandLength = 0;
            BandMerges = 0;
            if (mergedWithin && bandRadius > mergeRadius) {
                Func<int, bool> fails = (t) => {
                    Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                    mesh.GetTriVertices(t, ref a, ref b, ref c);
                    InPiece pc = pieces[mesh.GetTriangleGroup(t)];
                    if (fill) { a.z = -a.z; b.z = -b.z; c.z = -c.z; }
                    if (collapsesMade.RegionNeedles.Count > 0) {
                        Index3i tv = mesh.GetTriangle(t);
                        Vector2d p0 = mesh.GetVertex(tv.a).xy, p1 = mesh.GetVertex(tv.b).xy, p2 = mesh.GetVertex(tv.c).xy;
                        if (collapsesMade.RegionNeedles.Contains(new XYEdge(p0, p1)) || collapsesMade.RegionNeedles.Contains(new XYEdge(p1, p2)) ||
                            collapsesMade.RegionNeedles.Contains(new XYEdge(p2, p0))) { RegionNeedleHits++; return true; }
                    }
                    bool slopeOk, supportOk;
                    check_piece(pc, a, b, c, out slopeOk, out supportOk);
                    return !(slopeOk && supportOk);
                };
                BandMerges = map.BandMerge(mesh, bandRadius, lambda, fill, fails, out bandLength);
                // (the length rounded up: a bound of the move)
                if (BandMerges > 0) bandLength = ExactInterval.Up(bandLength);
            }
            int refusedForBound = 0;
            double largestRefused = 0;
            int flips = mayMerge ? SlopeMap.FlipNeedles(mesh, mergeRadius, flipShare, out refusedForBound, out largestRefused) : 0;
            lastRefusedBound = refusedForBound > 0 ? largestRefused : 0;       // (of the last realization: the failing one decides)
            if (map.DroppedTriangles > 0 && boundary_is_toe_limit_or_cap(mesh, map, cap) == false) {
                if (strictOnly) crackAfterStrict = true;
                return fail(Statuses.Failed, "the realization left a crack (dropped triangles of a face narrower than the rounding)");
            }
            int repairs = (map.MergedCount > 0 || BandMerges > 0 ? 1 : 0) + (flips > 0 ? 1 : 0);
            MergedPositions = map.MergedCount; NeedleFlips = flips; MaxMergeDistance = bandLength;
            // (the lowering the repairs need: a merge within r as today; band merges by the largest move of an original
            // position (chains included, capped by the band radius), plus r if the merge within r moved positions too,
            // as a band merge can take labels the merge brought from up to r away (the moves add up); today's value
            // without band merges. Per realization: the band merges are decided on this one)
            double need;
            if (BandMerges == 0)
                need = repairs > 0 ? repairLambda(repairs) : 0;     // (today's, bit for bit)
            else
                need = bandRepairLambda(ExactInterval.Up((map.MergedCount > 0 ? mergeRadius : 0) + bandLength), flips > 0 ? 1 : 0);
            // (a rerun with a scaled flip share: the flips' own part of the lowering grows by the same F - 1 shares)
            if (flips > 0) need = WithFlipExtra(need, flipExtra);
            MergeLambdaRequired = need;
            if (repairs > 0 && lambda < need) {
                br.MergeLambda = need;
                phase("realize");
                count();
                return Statuses.SlopeViolation;
            }
            phase("realize");
            double maxRatio = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, cc = Vector3d.Zero;
                mesh.GetTriVertices(tid, ref a, ref b, ref cc);
                InPiece pc = pieces[mesh.GetTriangleGroup(tid)];
                if (fill) { a.z = -a.z; b.z = -b.z; cc.z = -cc.z; }
                bool slopeOk, supportOk;
                check_piece(pc, a, b, cc, out slopeOk, out supportOk);
                if (slopeOk == false) br.SlopeFailures++;
                if (supportOk == false)
                    br.MaxExcess = Math.Max(br.MaxExcess, piece_excess(pc, a, b, cc));
                if (slopeOk == false || supportOk == false) {
                    bad.Add(tid);
                    continue;
                }
                maxRatio = Math.Max(maxRatio, ratio_bound(a, b, cc, pc.Spec));
            }
            // consistently oriented: the two triangles of an interior edge run along it in opposite directions (two
            // counter-clockwise triangles on the same side of an edge would overlap; the overlay needs a height field)
            foreach (int e in mesh.EdgeIndices()) {
                Index2i et = mesh.GetEdgeT(e);
                if (et.b < 0) continue;
                Index2i ev = mesh.GetEdgeV(e);
                if (runs_along(mesh.GetTriangle(et.a), ev.a, ev.b) == runs_along(mesh.GetTriangle(et.b), ev.a, ev.b))
                    return fail(Statuses.Failed, FormattableString.Invariant($"the realized slope surface folds over at edge {e}"));
            }
            br.Mesh = mesh;
            LastRealized = mesh;
            LastPieceKinds = pieces.Select(p => p.Kind).ToArray();
            br.BadMesh = mesh;
            phase("check");
            count();
            if (bad.Count > 0)
                return Statuses.SlopeViolation;
            MaxSlopeRatio = maxRatio;
            // the ramps' width oracle (TERRAIN_RAMPS.md): each road's nominal strip is road, of at least Width
            if (rampNominal != null && rampNominal.Count > 0) {
                Statuses cs = ramp_coverage(mesh, pieces);
                phase("ramps");
                if (cs != Statuses.Success)
                    return cs;
            }
            if (Terrain == null) {
                br.AcrossToes = slopes_across_toes(map, mesh, pieces, null);
                return Statuses.Success;
            }

            // the overlay with the terrain (TERRAIN.md 5.5)
            checkCancel();
            var kinds = new Dictionary<int, int>();
            foreach (int e in mesh.BoundaryEdgeIndices()) {
                Index2i ev = mesh.GetEdgeV(e);
                List<int> b0, b1;
                int kind = SlopeTerrainOverlay.KindOther;
                if (map.BarriersAt.TryGetValue(mesh.GetVertex(ev.a).xy, out b0) && map.BarriersAt.TryGetValue(mesh.GetVertex(ev.b).xy, out b1))
                    foreach (int bar in b0)
                        // (a toe on another toe's end line, joined by a merge: the edge is on both, and the toe counts)
                        if (b1.Contains(bar)) {
                            kind = bar < map.ToeBarrierCount ? SlopeTerrainOverlay.KindToe : SlopeTerrainOverlay.KindLateral;
                            if (kind == SlopeTerrainOverlay.KindToe) break;
                        }
                kinds[e] = kind;
            }
            if (wideToeBand) UsedToeBand = MathUtil.MaxExact(UsedToeBand, 2 * UsedToeLowering);
            var overlay = new SlopeTerrainOverlay(mesh, Terrain, fill, kinds, CancelF, UsedToeBand) { EarlierUnder = terrainUnder };
            reachedCap = false;
            bool overlayOk = overlay.Compute();
            if (terrainUnder != null && overlay.Under == terrainUnder) TerrainReuses++;
            terrainUnder = overlay.Under;
            reachedCap = overlay.ReachedHeightLimit;
            if (overlayOk == false)
                return overlay.NotHeightField ? fail(Statuses.NotHeightField, overlay.Problem) : fail(Statuses.Failed, "overlay: " + overlay.Problem);
            br.CatchLines = overlay.CatchLines;
            br.Overlay = overlay;
            br.LeftAtToe = overlay.LeftNearToe(Tolerance);
            br.AcrossToes = slopes_across_toes(map, mesh, pieces, overlay);
            // (what only a result needs: not made for a region that fails the check below and is made again)
            Action measure = () => {
                Measured++;
                // the gradient and the contact of each catch-line segment (its uncertainty when Compute ends)
                for (int li = 0; li < overlay.CatchLines.Count; ++li) {
                    CatchLine l = overlay.CatchLines[li];
                    l.Gradient.Clear(); l.Tangential.Clear(); l.Uncertainty.Clear(); l.ProvenUncertainty.Clear(); l.ProvenBand.Clear();
                    foreach (int fi in overlay.CatchFaces[li]) {
                        double g; bool coplanar;
                        overlay.SegmentContact(fi, out g, out coplanar);
                        l.Gradient.Add(g); l.Tangential.Add(coplanar);
                    }
                }
                // the proven bound of each segment (without the snap's move, added with the estimate's), TERRAIN.md 5.5
                {
                    var proven = SlopeCatchLineBound.Compute(overlay, Tolerance, Math.Max(0, TerrainVerticalUncertainty), UsedToeBand > 0 ? ExactInterval.Up(lastEz + UsedToeBand) : lastEz, br.BandWithoutLine, out CatchLineBandSlack);
                    for (int li = 0; li < overlay.CatchLines.Count; ++li) overlay.CatchLines[li].ProvenBand.AddRange(proven[li]);
                }
                overlay.Integrate(pieces.Count, out br.Volumes, out br.PlanAreas, out br.SlopeAreas);
                phase("measure");
            };
            phase("overlay");
            // (a local height limit that the region reaches is raised and everything built again: no composite now)
            if (reachedCap && capMayGrow)
                return fail(Statuses.NoDaylight, "the region reaches the local height limit");
            if (BuildComposite == false) measure();
            foreach (var kv in overlay.PhaseSeconds) {
                double t0;
                PhaseSeconds.TryGetValue("overlay-" + kv.Key, out t0);
                PhaseSeconds["overlay-" + kv.Key] = t0 + kv.Value;
            }
            if (BuildComposite) {
                // the clipped slope triangles get the same exact check (O1). It runs on each build's region as soon as the
                // region is made (RegionCheck), so a build whose region fails does not copy the rest of the terrain; the
                // last call is on the final region, the one that counts, as before
                // (an exception of the check is kept and thrown where the check after the whole composite threw it:
                // after a successful build, not inside it, where Build would catch it)
                int regionSlopeFailures = 0;
                double regionExcess = 0;
                var regionBad = new List<int>();
                Exception regionError = null;
                Func<DMesh3, bool> check_region = (region) => {
                    foreach (int tid in region.TriangleIndices()) {
                        Vector3d a = Vector3d.Zero, b = Vector3d.Zero, cc = Vector3d.Zero;
                        region.GetTriVertices(tid, ref a, ref b, ref cc);
                        InPiece pc = pieces[region.GetTriangleGroup(tid)];
                        if (fill) { a.z = -a.z; b.z = -b.z; cc.z = -cc.z; }
                        bool slopeOk, supportOk;
                        check_piece(pc, a, b, cc, out slopeOk, out supportOk);
                        if (slopeOk == false) regionSlopeFailures++;
                        if (supportOk == false)
                            regionExcess = Math.Max(regionExcess, piece_excess(pc, a, b, cc));
                        if (slopeOk == false || supportOk == false)
                            regionBad.Add(tid);
                    }
                    return regionBad.Count == 0;
                };
                Func<DMesh3, bool> regionCheck = (region) => {
                    regionSlopeFailures = 0; regionExcess = 0; regionBad = new List<int>(); regionError = null;
                    try {
                        return check_region(region);
                    } catch (Exception e) when ((e is OperationCanceledException) == false) {
                        regionError = e;
                        return true;
                    }
                };
                // (the realized surface's budget without the snap: the mixed composite of Direction Auto takes both runs')
                // (and the toe band: the terrain's part ends that much off the terrain at the catch line)
                SnapBudget = UsedToeBand > 0 ? ExactInterval.Up(budget_without_snap() + UsedToeBand) : budget_without_snap();
                var comp = new SlopeComposite(overlay, pieces.Count, minFeature, CancelF) {
                    CopyTerrain = CompositeKind == CompositeKinds.Full, RegionCheck = EarlyRegionCheck ? regionCheck : null
                };
                if (comp.Build() == false) {
                    composeThrown = comp.Thrown;
                    phase("composite");
                    measure();
                    return fail(Statuses.CompositeFailed, "composite: " + comp.Problem);
                }
                phase("composite");
                bool regionFailed = EarlyRegionCheck ? comp.RegionFailed : regionCheck(comp.Region) == false;
                if (regionError != null) System.Runtime.ExceptionServices.ExceptionDispatchInfo.Capture(regionError).Throw();
                if (comp.RegionFailed && comp.CopyTerrain) SkippedTerrainCopies++;
                CompositeBuilds += comp.Builds;
                if (regionFailed) {
                    regionViolation = true;
                    // (the realized triangles the failing ones were cut from, with an edge the band merge may take: on the
                    // next realization of this build it takes them as failing, TERRAIN.md 5.5. A realized needle passes
                    // the check with its own corners, but its clipped part has new corners on its long edges, whose z are
                    // rounded again, and over its short width that tilts the plane by e_z / width)
                    if (mergedWithin && bandRadius > mergeRadius)
                        foreach (int rt in regionBad) {
                            Vector2d[] par;
                            if (comp.RegionParent.TryGetValue(rt, out par) == false) continue;
                            for (int j = 0; j < 3; ++j) {
                                Vector2d e0 = par[j], e1 = par[(j + 1) % 3];
                                if (e0.Distance(e1) > bandRadius) continue;
                                if (collapsesMade.RegionNeedles.Add(new XYEdge(e0, e1))) { br.NewRegionNeedles++; RegionNeedles++; }
                            }
                        }
                    br.SlopeFailures += regionSlopeFailures;
                    br.MaxExcess = Math.Max(br.MaxExcess, regionExcess);
                    bad.AddRange(regionBad);
                    br.BadMesh = comp.Region;
                    return Statuses.SlopeViolation;
                }
                measure();
                // the snap certificate (TERRAIN.md 5.5): the budget of the realized surface (its sum rounded up), plus the exact bound
                // of the deviation that the catch points' moves made, within Tolerance; else a larger margin δ, whose
                // smaller MinFeatureSize moves them less
                double dev = comp.SnapDeviation(Tolerance - SnapBudget);
                CatchMove = CatchLineMove(comp);
                SnapCertificate = dev; SnapTriangles = comp.SnapTriangles; SnapTriangleBounds = comp.SnapTriangleBounds; SnapStep = comp.SnapStep; SnapMoves = comp.SnapMoves;
                phase("certificate");
                if (!(ExactInterval.Up(SnapBudget + dev) <= Tolerance)) {
                    br.CertFail = cert_message(comp, dev, SnapBudget);
                    return Statuses.SlopeViolation;
                }
                br.CatchLines = comp.PlacedCatchLines();
                br.Region = comp.Region;
                br.Composite = comp.Composite;
                br.Replaced = comp.Replaced.ToList();
                br.TerrainVertexOf = comp.TerrainVertexOf;
                br.CompositeVertexOf = comp.CompositeVertexOf;
            }
            return overlay.NoDaylight ? fail(Statuses.NoDaylight, "the slope does not reach the terrain everywhere within its footprint") : Statuses.Success;
        }

        /// <summary> the budget of the last build's realized surface without the snap (TERRAIN.md 5.4, 5.5), its sum rounded up </summary>
        internal double SnapBudget;
        /// <summary> tests: the last certificate's bound D, the composite triangles it bounded, its step width m </summary>
        internal double SnapCertificate, SnapStep;
        internal List<int> SnapTriangles = new List<int>();
        internal List<double> SnapTriangleBounds = new List<double>();
        internal List<KeyValuePair<Vector2d, int>> SnapMoves = new List<KeyValuePair<Vector2d, int>>();

        // the tolerance budget with the measured parts (TERRAIN.md 5.4): the λ bound, the margin's share, the realization
        // merge, the facets at the quantized angle and the band merge's move (if it merged), each term as the budget
        // computes it, the sum rounded up
        // (set by build: the terms that do not depend on the realization)
        double snapBase, snapSMax, snapExy, snapMergeRadius;
        /// <summary> tests: the snap budget's base without the ramps' share, and the share of the last build </summary>
        internal double snapBaseWithoutRamps, UsedRampShare;
        internal double SnapRampPart { get { return snapBase - snapBaseWithoutRamps; } }
        internal double budget_without_snap()
        {
            double band = BandMerges > 0 ? ExactInterval.Up(4 * snapSMax * ExactInterval.Up(ExactInterval.Up(snapMergeRadius + MaxMergeDistance) + snapExy)) : 0;
            return ExactInterval.Up(snapBase + band);
        }

        string cert_message(SlopeComposite comp, double dev, double budget)
        {
            return FormattableString.Invariant($"the composite is not certified: its catch points moved (one at the largest deviation at ({comp.SnapWorstCatchAt.x:R}, {comp.SnapWorstCatchAt.y:R}), ")
                 + FormattableString.Invariant($"{comp.SnapWorstCatchOwn.xy.Distance(comp.SnapWorstCatchAt.xy):G3} from its own position) and changed the surface by up to {dev:G3}, ")
                 + FormattableString.Invariant($"where at most {Tolerance - budget:G3} fits into Tolerance (TERRAIN.md 5.5)");
        }

        // every boundary edge of the realized surface lies on a toe or lateral limit (both ends on a barrier) or on the
        // level line of the cap (both ends on the cap's plane): no crack inside
        // SlopesAcrossToes of one run: the triangles at a segment of an open toe, on its design side, of another toe's pieces; with a terrain
        // those that the region has at that segment
        List<Index2i> slopes_across_toes(SlopeMap map, DMesh3 mesh, List<InPiece> pieces, SlopeTerrainOverlay overlay)
        {
            var found = new HashSet<Index2i>();
            if (Toes.Count > 1) {
                var at = new Dictionary<Index2i, Index2i>();        // (edge, triangle) -> the pair
                foreach (int e in mesh.EdgeIndices()) {
                    Index2i ev = mesh.GetEdgeV(e), et = mesh.GetEdgeT(e);
                    List<int> b0, b1;
                    if (map.BarriersAt.TryGetValue(mesh.GetVertex(ev.a).xy, out b0) == false || map.BarriersAt.TryGetValue(mesh.GetVertex(ev.b).xy, out b1) == false) continue;
                    foreach (int bar in b0) {
                        // (a toe segment's barrier is its piece)
                        if (bar >= map.ToeBarrierCount || b1.Contains(bar) == false || Toes[pieces[bar].Toe].Closed) continue;
                        InPiece toe = pieces[bar];
                        int design = Toes[toe.Toe].Side == SlopeToe.Sides.Left ? -1 : 1;
                        foreach (int t in new[] { et.a, et.b }) {
                            if (t < 0 || pieces[mesh.GetTriangleGroup(t)].Toe == toe.Toe) continue;
                            Index3i tv = mesh.GetTriangle(t);
                            int v = tv.a != ev.a && tv.a != ev.b ? tv.a : tv.b != ev.a && tv.b != ev.b ? tv.b : tv.c;
                            if (ExactPredicates.Orient2d(toe.A.xy, toe.B.xy, mesh.GetVertex(v).xy) == design)
                                at[new Index2i(e, t)] = new Index2i(pieces[mesh.GetTriangleGroup(t)].Toe, toe.Toe);
                        }
                    }
                }
                if (overlay == null) found.UnionWith(at.Values);
                else if (at.Count > 0)
                    foreach (SlopeTerrainOverlay.Face f in overlay.Faces) {
                        if (f.Region == false) continue;
                        foreach (SlopeTerrainOverlay.OEdge oe in f.Edges) {
                            Index2i pair;
                            if (SlopeTerrainOverlay.ekind(oe.Key) == 0 && at.TryGetValue(new Index2i(SlopeTerrainOverlay.eedge(oe.Key), f.TA), out pair)
                                && (overlay.Sign[oe.P] < 0 || overlay.Sign[oe.Q] < 0)) found.Add(pair);
                        }
                    }
            }
            return found.OrderBy(p => p.a).ThenBy(p => p.b).ToList();
        }

        static bool boundary_is_toe_limit_or_cap(DMesh3 mesh, SlopeMap map, int cap)
        {
            foreach (int e in mesh.BoundaryEdgeIndices()) {
                Index2i ev = mesh.GetEdgeV(e);
                bool bar = map.OnBarrier[ev.a] && map.OnBarrier[ev.b];
                bool level = map.OutLabels[ev.a].Contains(cap) && map.OutLabels[ev.b].Contains(cap);
                if (bar == false && level == false) return false;
            }
            return true;
        }

        // does triangle t have the directed edge a -> b?
        static bool runs_along(Index3i t, int a, int b)
        {
            return (t.a == a && t.b == b) || (t.b == a && t.c == b) || (t.c == a && t.a == b);
        }

        // the plane of (a, b, c) at p's XY minus p.z, its positive part (for the measured toe lowering): exact, rounded
        // to nearest, so a triangle that fails the support check has an excess > 0 even where doubles cannot see it
        // how far the point p lies above the plane of (a, b, c) (0 if on or below)
        static double vertex_excess(Vector3d a, Vector3d b, Vector3d c, Vector3d p)
        {
            ExactDyadic ax = ExactDyadic.Of(a.x), ay = ExactDyadic.Of(a.y), az = ExactDyadic.Of(a.z);
            ExactDyadic ux = ExactDyadic.Of(b.x) - ax, uy = ExactDyadic.Of(b.y) - ay, uz = ExactDyadic.Of(b.z) - az;
            ExactDyadic wx = ExactDyadic.Of(c.x) - ax, wy = ExactDyadic.Of(c.y) - ay, wz = ExactDyadic.Of(c.z) - az;
            ExactDyadic nx = uy * wz - uz * wy, ny = uz * wx - ux * wz, nz = ux * wy - uy * wx;
            if (nz.Sign == 0) return 0;
            ExactDyadic num = (ExactDyadic.Of(p.z) - az) * nz + nx * (ExactDyadic.Of(p.x) - ax) + ny * (ExactDyadic.Of(p.y) - ay);
            double e = ExactDyadic.Quotient(num, nz);
            return (MathUtil.IsFinite(e) && e > 0) ? e : 0;
        }

        static double plane_excess(Vector3d a, Vector3d b, Vector3d c, Vector3d p)
        {
            ExactDyadic ax = ExactDyadic.Of(a.x), ay = ExactDyadic.Of(a.y), az = ExactDyadic.Of(a.z);
            ExactDyadic ux = ExactDyadic.Of(b.x) - ax, uy = ExactDyadic.Of(b.y) - ay, uz = ExactDyadic.Of(b.z) - az;
            ExactDyadic wx = ExactDyadic.Of(c.x) - ax, wy = ExactDyadic.Of(c.y) - ay, wz = ExactDyadic.Of(c.z) - az;
            ExactDyadic nx = uy * wz - uz * wy, ny = uz * wx - ux * wz, nz = ux * wy - uy * wx;
            if (nz.Sign == 0) return 0;
            // (z_plane - pz) nz = az nz - nx (px - ax) - ny (py - ay) - pz nz
            ExactDyadic num = (az - ExactDyadic.Of(p.z)) * nz - nx * (ExactDyadic.Of(p.x) - ax) - ny * (ExactDyadic.Of(p.y) - ay);
            double e = ExactDyadic.Quotient(num, nz);
            return (MathUtil.IsFinite(e) && e > 0) ? e : 0;
        }

        // an upper bound of slope / spec slope (the triangle passed the exact check, so at most 1): the double ratio,
        // increased, if the exact check proves it, else 1
        static double ratio_bound(Vector3d a, Vector3d b, Vector3d c, SlopeSpec spec)
        {
            Vector3d n = (b - a).Cross(c - a);
            double r = Math.Sqrt(n.x * n.x + n.y * n.y) / Math.Abs(n.z) / spec.S * (1 + 1e-9);
            if (!(r < 1) || spec.ExactlyCheckable == false)
                return 1;
            double limit = ExactInterval.Up(r * spec.S);
            return Slope.IsNotSteeper(a, b, c, SlopeSpec.Rise(limit)) ? Math.Min(1, RatioOfLimit(limit, spec.S)) : 1;
        }

        // the merge of the realization (TERRAIN_1B_PLAN.md, reviews): positions nearer than 64 e_xy are one vertex; the
        // triangles of a moved vertex leave their cells, below S̃ by at most 4 sMax (r + e_xy), which the budget
        // reserves, and above it by at most 2 sMax (r + e_xy), which the toe lowering of a merging build covers
        internal static double ToeBand(double sMax, double minFeature) { return ExactInterval.Up(sMax * minFeature); }
        internal static double MergeRadius(double exy) { return 64 * exy; }
        // the below share: a merge 4 sMax (r + e_xy), the needle flips at most FlipShare (each flip changes the surface
        // most at the crossing of the quad's diagonals; FlipNeedles adds these changes per triangle and refuses a flip
        // beyond the share)
        internal static double MergeShare(double exy, double sMax) { return 4 * sMax * (MergeRadius(exy) + exy) + FlipShare(exy, sMax); }
        // the F - 1 further flip shares of a rerun with the flip share scaled by F (0 for F = 1: every budget is today's, bit for bit),
        // rounded up: the budget of the below share, the lowering of the flips and the room of the band merges count them. The
        // sum of the shares stays within Tolerance at every F because the build refuses (the cone facets need a positive share of
        // Tolerance: facetShare = Tolerance - lambdaBound - delta term - mergeShare - snap - ramps > 0) where it would not
        internal static double FlipExtra(double exy, double sMax, double scale)
        {
            return scale > 1 ? ExactInterval.Up((scale - 1) * FlipShare(exy, sMax)) : 0;
        }
        // the largest change of the surface by needle flips, which FlipNeedles enforces (above and below)
        internal static double FlipShare(double exy, double sMax) { return 2 * sMax * (MergeRadius(exy) + exy); }
        // the lowering a realization with k kinds of repair needs (merge, flips): the rounding of a vertex and
        // 2 sMax (r + e_xy) above S̃ for each
        internal static double RepairLambda(double ez, double exy, double sMax, int k) { return 4 * ez + 2 * k * sMax * (MergeRadius(exy) + exy); }
        internal static double MergeLambda(double ez, double exy, double sMax) { return RepairLambda(ez, exy, sMax, 1); }
        // the merge radius of the band (TERRAIN.md 5.4): at most MinFeatureSize; within the facet share's slack the part
        // below S̃ of a band merge after a merge within r, 4 sMax (r + r_band + e_xy); within λ's bound its lowering and
        // today's flips; at least today's r (then no band merges). Rounded down (4 sMax and 2 sMax are exact)
        internal static double BandMergeRadius(double exy, double ez, double sMax, double minFeature, double facetSlack, double lambdaBound)
        {
            double r = MergeRadius(exy);
            double bySlack = ExactInterval.Down(ExactInterval.Down(ExactInterval.Down(facetSlack / (4 * sMax)) - r) - exy);
            double byLambda = ExactInterval.Down(ExactInterval.Down(ExactInterval.Down(ExactInterval.Down(lambdaBound - RepairLambdaUp(ez, exy, sMax, 1)) / (2 * sMax)) - exy) - r);
            return Math.Max(r, Math.Min(minFeature, Math.Min(bySlack, byLambda)));
        }
        // RepairLambda rounded up (an upper bound of 4 ez + 2 k sMax (r + e_xy))
        internal static double RepairLambdaUp(double ez, double exy, double sMax, int k)
        {
            return ExactInterval.Up(ExactInterval.Up(4 * ez) + ExactInterval.Up(2 * k * sMax * ExactInterval.Up(MergeRadius(exy) + exy)));
        }
        // the lowering the repairs need with band merges (TERRAIN.md 5.4), rounded up: the rounding of a vertex, the
        // merges' move l (r + the band length when both kinds merged), and today's flips (2 sMax (r + e_xy))
        internal static double BandRepairLambda(double ez, double exy, double sMax, double l, int flips)
        {
            double r = MergeRadius(exy);
            double merge = ExactInterval.Up(2 * sMax * ExactInterval.Up(Math.Max(l, r) + exy));
            double flip = flips > 0 ? ExactInterval.Up(2 * sMax * ExactInterval.Up(r + exy)) : 0;
            return ExactInterval.Up(ExactInterval.Up(ExactInterval.Up(4 * ez) + merge) + flip);
        }
        /// <summary> diagnostics: the caps tried by the local height limit (1: not raised; 0 without it) </summary>
        internal int CapRounds;
        /// <summary> tests: the rounds of the start estimate of the local height limit (0: the highest terrain at the toe) </summary>
        internal int CapEstimateRounds = 16;
        /// <summary> diagnostics of the last realization: needles flipped </summary>
        internal int NeedleFlips;
        /// <summary> diagnostics of the last realization: the largest move of an original position by band merges (an upper bound) </summary>
        internal double MaxMergeDistance;
        /// <summary> diagnostics of the last build: today's merge radius r = 64 e_xy, and the band's </summary>
        internal double UsedMergeRadius, UsedBandMergeRadius;
        /// <summary>
        /// tests: check the composite's region as soon as it is made (default), so a build whose region fails skips the
        /// copy of the rest of the terrain; false: after the whole composite (the reference: the same results)
        /// </summary>
        internal bool EarlyRegionCheck = true;
        /// <summary>
        /// diagnostics: the short edges of realized triangles of this Compute that the band merge takes as failing because
        /// their clipped parts in the composite's region failed the exact check (TERRAIN.md 5.5), and how often the band
        /// merge found a triangle with such an edge. (Only for the single runs: the mixed composite of Direction Auto has its
        /// own region check without this feedback, as each run certified its own region)
        /// </summary>
        internal int RegionNeedles, RegionNeedleHits;
        /// <summary>
        /// diagnostics of an InvalidInput for too many cone facets: the tolerance its message names, from which the facets fit
        /// (at the margin of that build; a SlopeViolation after a raised margin names one too); 0 otherwise, also when no
        /// Tolerance fits within MaxFanDirections
        /// </summary>
        internal double FanTolerance;
        // (a run that only checks its facets, FanTolerance, and stops before the planes: the search of the named Tolerance)
        bool fanCheckOnly;
        const string FacetsChecked = "only the facets were checked";
        const string FacetsFitFrom = "; the facets fit from Tolerance ";
        const string NoFit = "; no Tolerance fits within MaxFanDirections (slopes far apart need more facets): raise it";
        // (the cap of the builds is the terrain's height plus Tolerance: no HeightLimit)
        bool capShiftsWithTolerance;
        // the last build's realization error of a stored height, 2 sMax e_xy + e_eval rounded up (TERRAIN.md 5.4)
        double lastEz;
        /// <summary> diagnostics of the last overlay: the slack of the catch-line bound's band on each side (TERRAIN.md 5.5) </summary>
        internal double CatchLineBandSlack;
        /// <summary>
        /// diagnostics of the last composite: the largest XY move of a catch point from the overlay's catch line to the composite
        /// (SlopeComposite.MaxCatchMove; 0 without a composite), added to the proven catch-line bound
        /// </summary>
        internal double CatchMove;

        /// <summary>
        /// the move of the catch points the proven catch-line bound adds (TERRAIN.md 5.5): measured on the composite, as the own
        /// snap and the merge can add up to almost 2 MinFeatureSize (not bounded by MinFeatureSize, the bound before the
        /// numerics review)
        /// </summary>
        internal static double CatchLineMove(SlopeComposite comp) { return comp.MaxCatchMove(); }
        /// <summary> diagnostics: realizations of this Compute whose final composite build failed the region check and skipped the terrain copy </summary>
        internal int SkippedTerrainCopies;
        /// <summary> diagnostics: composite builds of this Compute, rebuilds included (after a successful Build) </summary>
        internal int CompositeBuilds;
        /// <summary> diagnostics: the toe points of the last run inside straight stretches (straight_runs) </summary>
        internal int StraightPointCount { get { return straightPoints.Count; } }
        /// <summary> diagnostics of the last realization: the targeted merges of the band (TERRAIN.md 5.4) </summary>
        internal int BandMerges;
        /// <summary> diagnostics: per failed build (attempt), the XY altitudes of its failing triangles </summary>
        internal List<List<double>> AttemptProblemAltitudes = new List<List<double>>();
        /// <summary> diagnostics of the last build: positions merged by the realization, and the lowering that requires </summary>
        internal int MergedPositions;
        /// <summary> tests and diagnostics: the slope surface of the last realization (also a failing one) </summary>
        internal DMesh3 LastRealized;
        /// <summary> tests: the kinds of the pieces of LastRealized's groups (0 toe, 1 road, 2 ramp wall) </summary>
        internal int[] LastPieceKinds;
        internal double MergeLambdaRequired;

        /// <summary> an upper bound of limit / s: rounded to nearest, one ulp up (s &gt; 0) </summary>
        internal static double RatioOfLimit(double limit, double s)
        {
            return ExactInterval.Up(limit / s);
        }

        List<SlopeMap.StraightPoint> straightPoints = new List<SlopeMap.StraightPoint>();
        Dictionary<Index2i, Vector2d> straightEnds = new Dictionary<Index2i, Vector2d>();     // (toe, end point): the stretch at the end of an open toe
    }


    /// <summary> exact validation of the toe polylines (TERRAIN.md 5.6): no crossings or touching, no overlaps </summary>
    internal static class ToeGeometry
    {
        public static bool Validate(List<List<Vector3d>> toes, List<bool> closed, out string why, out Index2i where)
        {
            why = ""; where = new Index2i(-1, -1);
            var segs = new List<(int toe, int i, Vector2d a, Vector2d b, int ia, int ib)>();
            for (int t = 0; t < toes.Count; ++t) {
                int n = toes[t].Count, m = closed[t] ? n : n - 1;
                for (int i = 0; i < m; ++i)
                    segs.Add((t, i, toes[t][i].xy, toes[t][(i + 1) % n].xy, i, (i + 1) % n));
            }
            // sweep in x
            var order = Enumerable.Range(0, segs.Count).OrderBy(k => Math.Min(segs[k].a.x, segs[k].b.x)).ThenBy(k => k).ToList();
            var active = new List<int>();
            foreach (int k in order) {
                var s = segs[k];
                double xmin = Math.Min(s.a.x, s.b.x);
                active.RemoveAll(j => Math.Max(segs[j].a.x, segs[j].b.x) < xmin);
                foreach (int j in active) {
                    var r = segs[j];
                    if (Math.Max(Math.Min(s.a.y, s.b.y), Math.Min(r.a.y, r.b.y)) > Math.Min(Math.Max(s.a.y, s.b.y), Math.Max(r.a.y, r.b.y)))
                        continue;
                    bool adjacent = s.toe == r.toe && (s.ia == r.ib || s.ib == r.ia);
                    if (adjacent) {
                        if (s.ia == r.ib && s.ib == r.ia) { why = "toe with two points"; where = new Index2i(s.toe, s.i); return false; }
                        // shared point p, other ends x (of s) and y (of r): overlap if y is on the ray from p towards x
                        Vector2d p = s.ia == r.ib ? s.a : s.b, x = s.ia == r.ib ? s.b : s.a, y = s.ia == r.ib ? r.a : r.b;
                        if (ExactPredicates.Orient2d(p, x, y) == 0 && dot_sign(x - p, y - p, p, x, y) > 0) {
                            why = "toe segments overlap (fold back)"; where = new Index2i(s.toe, Math.Max(s.i, r.i)); return false;
                        }
                        continue;
                    }
                    if (touch(s.a, s.b, r.a, r.b)) {
                        why = (s.toe == r.toe) ? "toe self-intersects or touches itself in XY" : FormattableString.Invariant($"toes {r.toe} and {s.toe} cross or touch");
                        where = new Index2i(s.toe, s.i);
                        return false;
                    }
                }
                active.Add(k);
            }
            return true;
        }

        // sign of (x - p) . (y - p), exactly
        static int dot_sign(Vector2d u, Vector2d v, Vector2d p, Vector2d x, Vector2d y)
        {
            ExactDyadic ux = ExactDyadic.Of(x.x) - ExactDyadic.Of(p.x), uy = ExactDyadic.Of(x.y) - ExactDyadic.Of(p.y);
            ExactDyadic vx = ExactDyadic.Of(y.x) - ExactDyadic.Of(p.x), vy = ExactDyadic.Of(y.y) - ExactDyadic.Of(p.y);
            return (ux * vx + uy * vy).Sign;
        }

        // closed segments intersect (touching counts)
        static bool touch(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            int o1 = ExactPredicates.Orient2d(a, b, c), o2 = ExactPredicates.Orient2d(a, b, d);
            int o3 = ExactPredicates.Orient2d(c, d, a), o4 = ExactPredicates.Orient2d(c, d, b);
            if (o1 * o2 < 0 && o3 * o4 < 0) return true;
            if (o1 == 0 && on_segment(a, b, c)) return true;
            if (o2 == 0 && on_segment(a, b, d)) return true;
            if (o3 == 0 && on_segment(c, d, a)) return true;
            if (o4 == 0 && on_segment(c, d, b)) return true;
            return false;
        }

        // p collinear with a, b: within the closed segment (coordinates compare exactly)
        static bool on_segment(Vector2d a, Vector2d b, Vector2d p)
        {
            return Math.Min(a.x, b.x) <= p.x && p.x <= Math.Max(a.x, b.x) && Math.Min(a.y, b.y) <= p.y && p.y <= Math.Max(a.y, b.y);
        }
    }
}
