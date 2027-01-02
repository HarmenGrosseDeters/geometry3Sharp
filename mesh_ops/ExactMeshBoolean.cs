// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace g3
{
    /// <summary>
    /// Input-face provenance of one triangle of an <see cref="ExactMeshBoolean"/> result: which input mesh and which
    /// triangle of that mesh produced it, and whether its orientation is reversed relative to that input triangle
    /// (for example on the cut cavity of a Difference, or after input reorientation).
    /// </summary>
    public struct TriangleProvenance : IEquatable<TriangleProvenance>
    {
        /// <summary> index into the input meshes (0 for MeshA, 1 for MeshB, or index into Meshes), or -1 if none </summary>
        public int MeshIndex;
        /// <summary> triangle id in the corresponding input mesh, or -1 if none </summary>
        public int SourceTriangle;
        /// <summary> true if the output triangle's orientation is opposite to the source input triangle </summary>
        public bool Reversed;

        /// <summary> sentinel value for an unused triangle id or missing provenance </summary>
        public static readonly TriangleProvenance None = new TriangleProvenance { MeshIndex = -1, SourceTriangle = -1, Reversed = false };

        /// <summary> true if MeshIndex and SourceTriangle are non-negative </summary>
        public bool IsValid { get { return MeshIndex >= 0 && SourceTriangle >= 0; } }

        /// <summary> exact component-wise equality </summary>
        public bool Equals(TriangleProvenance other)
        {
            return MeshIndex == other.MeshIndex && SourceTriangle == other.SourceTriangle && Reversed == other.Reversed;
        }

        /// <summary> exact component-wise equality </summary>
        public override bool Equals(object obj)
        {
            return obj is TriangleProvenance other && Equals(other);
        }

        /// <summary> deterministic integer hash </summary>
        public override int GetHashCode()
        {
            return ((MeshIndex * 397) ^ (SourceTriangle * 17)) ^ (Reversed ? 1 : 0);
        }

        /// <summary> exact equality </summary>
        public static bool operator ==(TriangleProvenance a, TriangleProvenance b) { return a.Equals(b); }
        /// <summary> exact inequality </summary>
        public static bool operator !=(TriangleProvenance a, TriangleProvenance b) { return a.Equals(b) == false; }
    }

    /// <summary>
    /// Boolean operations (union, intersection, difference) of two triangle meshes, with exact arithmetic:
    /// the intersection curves, the retriangulation and the inside/outside decisions are computed exactly
    /// (ExactMeshArrangement), so touching, coplanar and nearly degenerate configurations give a closed
    /// result, at any scale. Only the output vertex coordinates are rounded to double.
    ///
    /// The solid of a mesh is where its winding number is positive (Zhou et al., "Mesh Arrangements for Solid
    /// Geometry", 2016), so self-intersecting meshes, nested and overlapping shells and duplicated faces are
    /// handled. The triangles of both meshes are split along all intersections, also of a mesh with itself.
    /// For each patch of pieces between intersection curves, the winding numbers of both meshes on its front
    /// side are counted exactly along a ray (signed crossings); the back side differs by the orientations of
    /// the triangles at the patch. A piece is part of the result if the operation is true on one side and
    /// false on the other, oriented towards the false side. Pieces where several triangles coincide are
    /// output once.
    ///
    /// The winding numbers are exact for meshes that are closed in the winding number sense (every edge used
    /// equally often in both directions; non-manifold edges and self-intersections are allowed). Other (open) meshes
    /// are refused by default (AllowOpenMeshes is false: Status OpenInput, unless the mesh has the role Sheet). With
    /// AllowOpenMeshes for such meshes the generalized winding number is used (Jacobson et al. 2013, fast approximation), with the
    /// solid where it is above 0.5, evaluated at every output piece (it varies within a patch: see Performance of open
    /// inputs below); then the result is generally not closed, also along edges where an open boundary
    /// of an input meets other pieces and the kept pieces run the edge the same way (ConflictEdges). An inside-out mesh (winding
    /// number -1) has an empty solid, so an operation whose result would lack it is refused by default (RefuseInsideOutInputs, Status InsideOutInput). A mesh with inconsistently oriented triangles (flipped faces) that is closed once
    /// they are oriented consistently is refused by default (Orientation = Refuse, Status InconsistentOrientation): which
    /// side is inside is not in the data, and the earlier rule (keep the orientation of the larger part by area) turned eg
    /// a cube tool with three of its six faces flipped into an empty tool, silently (#1210). With Orientation =
    /// AreaMajority (and always for a mesh that stays open, with AllowOpenMeshes) each component (triangles connected
    /// across edges with two triangles, by vertex position) is oriented consistently, keeping the orientation of the
    /// larger part by area (ReorientedTriangles); components that cannot be oriented are left as they are. With Orientation =
    /// ByNesting, an input that is closed modulo 2 and embedded is oriented by nesting instead (the front of every triangle faces
    /// the even side; one exact ray per component, no area), also where it is consistently oriented, so an inside-out cube
    /// becomes a cube; it is refused with SelfIntersectingInconsistent if it self-intersects and is inconsistently oriented.
    /// InsideOutCells (with CountInsideOutCells) reports the closed components that are inside-out (their solid is empty or reversed). Where solids touch along an edge, the result is
    /// non-manifold there when welded by position, by design (as in Manifold): the triangles at such an edge are split
    /// into manifold pairs with copies of its vertices (NonManifoldEdges); Contacts counts the positions with two or more
    /// vertices, so that a caller that welds (eg writes STL) knows. Two different exact points that round to one double
    /// would be such a contact as well, one the exact solid does not have: SafeRounding separates them (see
    /// MeshRoundingRepair.InitialFalseContacts) and RoundingClean requires that none is left. Degenerate (zero-area) input
    /// triangles are dropped. The rounding of new vertices can create tiny self-intersections, and intersection
    /// points that nearly coincide give degenerate slivers: SafeRounding repairs both after the rounding
    /// (MeshRoundingRepair, verified with exact predicates on the doubles; it moves the surface by up to RoundingMaxDisplacement
    /// of the diagonal, and the volume of the result changes with it by up to that distance times the area: Rounding.VolumeChange
    /// reports the change), ComputeExactVertices gives the
    /// exact rational coordinates of the vertices instead.
    /// New vertices that lie exactly inside a flat region of the result or on a straight edge between two flat
    /// regions (eg the crossings of the edges of overlapping coplanar faces) are removed and the regions
    /// retriangulated (SimplifyFlatRegions, ExactPlanarSimplify), so that repeated booleans do not split the
    /// faces again and again at rounded points.
    ///
    /// Usage: construct with the two meshes and the operation, call Compute(), and read Result (a new mesh;
    /// the inputs are not modified). Compute() returns false and sets Error for null inputs, non-finite
    /// coordinates, open meshes when AllowOpenMeshes is false, or a result that is not clean with StrictRounding; it throws InvalidOperationException in the
    /// (not expected) case that no non-degenerate ray is found. Result has no normals, colors, UVs or groups.
    /// Compute() can be called again after changing the meshes or the operation.
    ///
    /// Cost: exact predicates behind floating-point filters (BigInteger only where the filters cannot decide);
    /// slower than floating-point methods, the phases run in parallel.
    ///
    /// Performance of open inputs: an open mesh's generalized winding number is evaluated at every output piece (one
    /// fast-winding query per piece and open mesh), not once per patch as the exact winding numbers of closed meshes;
    /// on the open Thingi10K cohort of docs/internal/design/LEVY_CLASSIFICATION.md (21 models, 63 operations) that costs 4.3
    /// times the total time of the per-patch evaluation (classification 18 times; up to 10 times on single
    /// operations, about 100 s). Closed inputs are not affected.
    /// Orientation (Refuse, AreaMajority, ByNesting) and CountInsideOutCells apply to the solid inputs only: a sheet is used as given, never reoriented, never oriented by
    /// nesting and never counted as inside-out (its orientation is the caller's statement, checked by prepare_sheet).
    /// Roles: an input can be given the role Sheet (Roles): an open, oriented cutting surface that is the tool of a Difference. Its
    /// normals point away from the part that is cut off: the cells of the first mesh (closed) that the sheet divides are labelled
    /// from the sheet pieces around them, front 0 (kept) and back 1 (inside the tool), exactly; where that is not possible (a free
    /// edge of the sheet inside the first mesh, a cell on both sides of the sheet, a part of the first mesh that the sheet does not
    /// touch, a sheet that is not an oriented manifold surface, a Union or Intersection) Compute() fails with Status SheetRefused and
    /// SheetReason, and nothing is guessed or repaired. The side convention is fixed: the front side of the sheet (where its normals point) is kept, the tool
    /// is behind it; a sheet that only touches the first mesh's surface, with no piece inside, separates nothing and is refused as UncutComponents.
    /// The part of the first mesh that the sheet does not touch is handled by
    /// SheetUncutSide where the first mesh has one shell and every part of the sheet (and of any other tool inside it) shares an edge with its surface or with a part that does; with several shells, or a part that floats, the nesting of the shells would be needed and the sheet is refused (SheetRefusal.UncutComponents, FloatingComponent).
    /// Prefer this class over <see cref="MeshBoolean"/> (floating-point, not robust, union of closed meshes
    /// only). Use <see cref="gs.MeshWindingNumberBoolean"/> instead when a remeshed, volumetric result is
    /// acceptable and very broken input (triangle soups) must give a closed mesh.
    ///
    /// Implemented from the papers cited here and in ExactMeshArrangement, no code taken over (docs/SOURCES.md).
    /// </summary>
    public partial class ExactMeshBoolean
    {
        /// <summary>
        /// the boolean operation; Difference is A minus B. With more than two meshes (Meshes): Union is inside
        /// any of them, Intersection inside all of them, Difference inside the first and none of the others.
        /// </summary>
        public enum Operations { Union = 0, Intersection = 1, Difference = 2 }

        /// <summary> result code of Compute() </summary>
        public enum BooleanStatus
        {
            /// <summary> Result is set (possibly empty, eg the intersection of disjoint meshes) </summary>
            Success = 0,
            /// <summary> no input mesh, a null mesh, or non-finite coordinates (see Error) </summary>
            InvalidInput = 1,
            /// <summary>
            /// a mesh is not closed in the winding number sense while AllowOpenMeshes is false (after flipped
            /// triangles are reoriented, see ReorientedTriangles)
            /// </summary>
            OpenInput = 2,
            /// <summary> Compute() was not called yet </summary>
            NotComputed = 3,
            /// <summary>
            /// StrictRounding: the rounded result is not clean within the relative bound (see Error: the defects
            /// left, where, and the drift the smallest rejected edit needed); Result is null
            /// </summary>
            RoundingNotClean = 4,
            /// <summary>
            /// MaxPieces: the arrangement would have more pieces than that (Counts["predicted_pieces"], or the certified
            /// Counts["piece_lower_bound"] with EnableEarlyPieceBudgetCheck); found before its
            /// triangulation, Result is null
            /// </summary>
            BudgetExceeded = 5,
            /// <summary> Cancellation was cancelled during Compute(); Result is null </summary>
            Cancelled = 6,
            /// <summary>
            /// Orientation = Refuse: a mesh is closed only after some of its triangles are flipped (inconsistently oriented
            /// faces); Error names the mesh and how many triangles disagree with the orientation of the larger part. Result is null
            /// </summary>
            InconsistentOrientation = 7,
            /// <summary>
            /// Orientation = ByNesting: a mesh that is closed modulo 2 has triangles that meet beyond a common edge or vertex
            /// (self-intersections, a vertex on another triangle's edge or face, coincident faces: SelfIntersectingPairs of its own
            /// arrangement is not 0) and some of its components are inconsistently oriented. Which side of a triangle is inside
            /// is then not decided by the parity of crossings (it alternates within the triangle), so the mesh cannot be
            /// oriented by nesting; Error names the mesh and the numbers. Result is null
            /// </summary>
            SelfIntersectingInconsistent = 8,
            /// <summary>
            /// an input with the role Sheet cannot be used as stated (see SheetReason, Error and the Sheet witness fields); Result is null.
            /// A sheet is never repaired, reoriented or classified by generalized winding numbers: it is an exact tool or it is refused
            /// </summary>
            SheetRefused = 9,
            /// <summary>
            /// RefuseInsideOutInputs: a closed input, or a closed part of it, is stored inside out and the result would lack its solid; Error names the input and the
            /// ways out. Result is null
            /// </summary>
            InsideOutInput = 10
        }

        /// <summary> the role of an input mesh (see Roles) </summary>
        public enum InputRole
        {
            /// <summary> a solid: the points with winding number above 0 (the default) </summary>
            Solid = 0,
            /// <summary>
            /// an open, oriented cutting surface used as a tool of a Difference: the part of the first mesh behind it (the side its normals
            /// point away from) is inside the tool, the part in front of it is outside. Exact, with no threshold: it needs the first mesh
            /// closed, the sheet an oriented manifold surface (every edge once or in both directions twice), no free edge of the sheet
            /// inside the first mesh, and no cell of the first mesh in front of one piece of the sheet and behind another (SheetRefusal).
            /// Only as a tool of a Difference, never as its first operand. The sheet is used as given (not reoriented, not repaired)
            /// </summary>
            Sheet = 1
        }

        /// <summary> what a sheet cannot be used for, or why not (SheetReason) </summary>
        public enum SheetRefusal
        {
            None = 0,
            /// <summary> the operation is a Union </summary>
            InUnion = 1,
            /// <summary> the operation is an Intersection </summary>
            InIntersection = 2,
            /// <summary> the first mesh is a sheet </summary>
            AsFirstOperand = 3,
            /// <summary> WindingPredicate is set (the winding numbers of a sheet are not integers of a solid) </summary>
            WithWindingPredicate = 4,
            /// <summary> the first mesh (the workpiece) is not closed in the winding number sense </summary>
            WorkpieceNotClosed = 5,
            /// <summary> an edge of the sheet is used by more than two triangles (by position); SheetWitnessTriangle names one </summary>
            NotSurface = 6,
            /// <summary> two triangles of the sheet run through an edge in the same direction (the sheet is not consistently oriented as given); SheetWitnessTriangle names one </summary>
            OrientationInconsistent = 7,
            /// <summary> a free edge (boundary edge) of the sheet lies inside the first mesh, not on its surface: the sheet does not separate; SheetWitnessPoint is one end </summary>
            RimInsideWorkpiece = 8,
            /// <summary>
            /// a cell of the first mesh is in front of a piece of the sheet and behind another (or both sides of one): SheetWitnessTriangle is the piece it is in front of, SheetWitnessTriangle2 the one it is behind.
            /// Also the reason for a free edge of a piece that belongs to another tool or another sheet, not to the sheet that is checked: that edge only shows as the two sides of the cell
            /// being one, while a free edge of the checked sheet itself is RimInsideWorkpiece. Also: the first mesh has two shells whose boxes nest (a cavity may lie in a shell) and
            /// the sheet marks cells of them with both labels: two cells of different shells are joined by no edge, so the cut cannot be checked without the nesting of the shells and
            /// is refused, also where it is consistent (a legitimate cut through a hollow body); shells with disjoint boxes are independent
            /// </summary>
            SidesInconsistent = 9,
            /// <summary> a part of the first mesh that no piece of the sheet touches, and UncutSide does not say where it is (or the first mesh has more than one shell, where this version cannot tell a separate part from a cavity); also a sheet that only touches the first mesh's surface (every piece of it that meets the first mesh lies on its surface, as a patch or a full sheet on a face: no piece inside, so it separates nothing), whatever UncutSide says </summary>
            UncutComponents = 10,
            /// <summary>
            /// a component of the sheet (a closed part, or any part with no edge in common with the first mesh's surface or with a part that has)
            /// floats inside the first mesh: its cell is not joined to the surface, so it may be the same region as a cell with the other label, which only
            /// the nesting of the shells could tell. Refused, also where it would be right (a closed bubble in the kept half), and whatever UncutSide says;
            /// SheetWitnessTriangle names a triangle of it
            /// </summary>
            FloatingComponent = 11
        }

        /// <summary> the side of the sheet that a part of the first mesh without any piece of the sheet is on (SheetUncutSide) </summary>
        public enum SheetUncutSides
        {
            /// <summary> refuse (SheetRefusal.UncutComponents) </summary>
            Refuse = 0,
            /// <summary> it is outside the tool: kept by the Difference </summary>
            Outside = 1,
            /// <summary> it is inside the tool: removed by the Difference </summary>
            Inside = 2
        }

        /// <summary> what Compute() does with a mesh whose triangles are inconsistently oriented (Orientation) </summary>
        public enum OrientationModes
        {
            /// <summary>
            /// a mesh with a component that is closed by itself only after flipping some of its triangles fails with Status
            /// InconsistentOrientation (default). A consistently oriented mesh is used as given (an inside-out one has an empty
            /// solid: see RefuseInsideOutInputs); a component that stays open is oriented by AreaMajority (its rim does not close a side either way)
            /// </summary>
            Refuse = 0,
            /// <summary>
            /// each component is oriented consistently, keeping the orientation of the larger part by area (ties within a
            /// relative 1e-9: of its first triangle); ReorientedTriangles counts the flips. A heuristic: with nearly equal
            /// parts the larger area is not the outside (a cube with three of six faces flipped becomes inside-out, an empty
            /// solid). For repairs of broken meshes, where any consistent orientation is wanted
            /// </summary>
            AreaMajority = 1,
            /// <summary>
            /// every input that is closed modulo 2 (each edge, by vertex position, has an even number of triangles) and embedded
            /// (no two of its triangles meet except in a common edge or vertex, so no self-intersection and no coincident faces)
            /// is oriented so that the front of every triangle faces the even side of the nesting: the depth of a point
            /// is the parity of the crossings of a ray from it with the triangles of its mesh, and the solid is the odd region.
            /// Each component (triangles connected across edges with two triangles, by vertex position) is decided by one exact ray
            /// from a triangle of it, no area is compared, so nested shells come out right (a cavity wall faces the cavity, a solid
            /// inside the cavity is solid again) and a consistently inside-out closed input becomes the solid it encloses.
            /// ReorientedTriangles counts the flips. Overlapping shells of one mesh are read even-odd (a doubly covered region is
            /// empty); such a mesh self-intersects, so it keeps its own orientation if it is oriented consistently (the winding
            /// number decides, as with Refuse) and is refused with SelfIntersectingInconsistent otherwise. The decision is made per
            /// input mesh, not per component: one pair of triangles that meet beyond a common edge or vertex anywhere in a mesh
            /// makes the whole mesh "not embedded". A component of such a mesh that is oriented consistently but encloses a negative
            /// volume (an inside-out solid, or the wall of a cavity: nesting cannot tell them apart there) is refused with
            /// InconsistentOrientation; one that encloses a positive volume keeps its orientation, so an outward-given cavity wall
            /// in a mesh that is not embedded is not flipped (nesting per component is not implemented). A component whose
            /// triangles all have no area has no side and is left as given. An input that is not closed modulo 2 is oriented as with
            /// AreaMajority (and refused as open unless AllowOpenMeshes). The extra arrangement of each input makes ByNesting cost
            /// more than the other modes (not benchmarked); DifferenceEach / IntersectEach prepare the shared first mesh again for every body
            /// </summary>
            ByNesting = 2
        }

        /// <summary>
        /// what to do with a mesh whose triangles are inconsistently oriented and that is closed once they agree (default
        /// Refuse: Status InconsistentOrientation). Meshes that stay open are oriented by AreaMajority in either mode (they
        /// fail with OpenInput anyway unless AllowOpenMeshes)
        /// </summary>
        // (a mesh with the role Sheet is not subject to it: it is used as given)
        public OrientationModes Orientation = OrientationModes.Refuse;

        /// <summary>
        /// budget: the largest number of pieces (triangles of the arrangement, Counts["pieces"]) that Compute() takes on;
        /// with more, it stops before the triangulation with Status BudgetExceeded. By default, the count is computed
        /// exactly after preparing the intersection crossings. 0 (the default): no limit.
        /// Pieces of open-input regions culled early before triangulation (#2409 R1) are excluded from MaxPieces,
        /// Counts["predicted_pieces"], and Counts["piece_lower_bound"] (since they are neither prepared nor built).
        /// The time of the classification grows with the pieces: for open input meshes, a winding number per piece and
        /// open mesh, most of them carried from a neighbouring piece.
        /// </summary>
        public long MaxPieces;

        /// <summary>
        /// For a positive MaxPieces, allow refusal before crossing preparation when distinct known vertices already
        /// certify that the arrangement exceeds the budget. On early refusal Counts["piece_lower_bound"] is a lower
        /// bound and Counts["predicted_pieces"] is absent. With this option and a positive budget, predicted_pieces
        /// is reported only after a complete prediction. When RegionClipping is on (the default), flat-edge ghost
        /// segments of embedded regions are excluded from the lower bound so it stays sound.
        /// Defaults to false.
        /// </summary>
        public bool EnableEarlyPieceBudgetCheck;

        /// <summary>
        /// Compute() checks it between its phases and within the long ones (intersections, triangulation,
        /// classification) and stops with Status Cancelled and no Result once it is cancelled; the instance can be
        /// computed again. Default: none.
        /// </summary>
        public System.Threading.CancellationToken Cancellation;

        /// <summary> the input meshes of A op B (not modified); unused if Meshes is set </summary>
        public DMesh3 MeshA, MeshB;
        /// <summary>
        /// the input meshes of an operation on any number of meshes, in one arrangement (not modified). If null,
        /// the inputs are MeshA and MeshB. Mesh i is entry i of the winding number vector of WindingPredicate.
        /// </summary>
        public List<DMesh3> Meshes;
        /// <summary>
        /// solid parts that an input stores with both sides of every triangle (files made for renderers have them, #3729) cancel to nothing in the winding number. true (default): the operation uses a
        /// copy with the side that faces out of each such part, as gs.SolidBooleanPipeline.DoubledPartsMode does. Triangles keep their ids. false: the inputs as given, eg for meshes of which the
        /// caller knows that opposite triangles have to cancel. Sheets (Roles) are always used as given
        /// </summary>
        public bool ReadOneSide = true;
        /// <summary> the inputs with parts that are stored with both sides, or null if there are none or ReadOneSide is false. With UnclearSides look at the result: it was a guess what is solid there </summary>
        public IReadOnlyList<gs.SolidBooleanDoubledInput> DoubledInputs { get; private set; }
        /// <summary> the operation computed by Compute() (unless WindingPredicate is set) </summary>
        public Operations Operation;
        /// <summary>
        /// the role of each input, in the order of Meshes (or A, B); null: all Solid; a shorter list: the others are Solid. An input with
        /// the role Sheet is an open, oriented cutting surface that is the tool of a Difference (see <see cref="InputRole.Sheet"/>); with a
        /// sheet, Compute() fails with Status SheetRefused (and SheetReason) unless the operation is a Difference and the sheet is not the
        /// first mesh. ExactWinding is false for a sheet.
        /// </summary>
        public List<InputRole> Roles;
        // the numbers that the texts of Error use for the inputs, in the order of Meshes; null: the index in Meshes. For a caller that hands over a part of its own inputs
        // (SolidBooleanPipeline without its thin inputs, or a batch of a union)
        internal IReadOnlyList<int> InputNumbers;
        int input_number(int m) { return InputNumbers != null && m < InputNumbers.Count ? InputNumbers[m] : m; }
        /// <summary>
        /// the side of a sheet that the part of the first mesh is on that no piece of the sheet touches (or reaches only as far as
        /// a free edge does not): Refuse (the default) fails with SheetRefusal.UncutComponents. Outside and Inside are applied only if the first
        /// mesh has a single shell (edge-connected boundary), and then only if every part of the sheet is joined to its surface (a part with no
        /// edge in common with the surface or with a part that has one is refused as FloatingComponent first): with several shells, a part that the
        /// sheet misses may be a cavity of a part it cuts, and that needs the nesting of the shells, so it is refused.
        /// </summary>
        public SheetUncutSides SheetUncutSide = SheetUncutSides.Refuse;
        /// <summary> the reason of Status SheetRefused, else None </summary>
        public SheetRefusal SheetReason;
        /// <summary> witness of SheetReason: the mesh of the sheet (index of Meshes) and the triangle(s) of its input mesh, -1 if none </summary>
        public int SheetWitnessMesh = -1, SheetWitnessTriangle = -1, SheetWitnessTriangle2 = -1;
        /// <summary> witness of SheetReason: a point (input coordinates, rounded) of the free edge, or of the conflicting or uncut cell </summary>
        public Vector3d SheetWitnessPoint;
        /// <summary> the cells that SidesInconsistent found with both marks, the cells that no sheet marks </summary>
        public int SheetConflictingCells, SheetUncutCells;
        /// <summary>
        /// if set, decides instead of Operation where the result's solid is (Zhou et al. 2016): called with the
        /// winding numbers of all input meshes at a point (entry i for mesh i, in the order of Meshes, or A, B),
        /// returns true for inside. The winding numbers are exact integers for closed meshes; for open meshes the
        /// generalized winding number w is rounded to ceil(w - 1/2) (so w > 1/2 is at least 1). Called on both
        /// sides of every patch, from one thread; the array is reused and must not be modified or kept. A point
        /// far from all meshes has all winding numbers 0, so a predicate that is true there gives an unbounded
        /// solid and no closed result. Examples: AtLeast(k), (w) => (w[0] > 0) != (w[1] > 0) (symmetric difference).
        /// </summary>
        public Func<int[], bool> WindingPredicate;

        /// <summary> seed of the far points of the rays (FarRng, SplitMix64): the result does not depend on it for closed inputs; for open inputs a value near a tie can, as a function of Seed alone </summary>
        internal int Seed = 31337;

        /// <summary> the result of Compute(): a new mesh (closed and manifold for closed inputs), or null if Compute() failed or SkipMeshOutput is true </summary>
        public DMesh3 Result;
        /// <summary> why Compute() failed, otherwise null </summary>
        public string Error;
        /// <summary> result code of Compute(); Success iff Compute() returned true </summary>
        public BooleanStatus Status = BooleanStatus.NotComputed;
        /// <summary>
        /// pairs of triangles of different meshes that intersect (in the arrangement: for Difference and Intersection with a
        /// closed first mesh, without the triangles of the other meshes that lie wholly outside it, which are left out; where the run
        /// drops that cull, #3507, they are counted too, here, in SelfIntersectingPairs and in Patches)
        /// </summary>
        public int IntersectingPairs;
        /// <summary>
        /// pairs of triangles of the same mesh that intersect (other than at shared vertices and edges); in the arrangement,
        /// as IntersectingPairs: self-intersections wholly outside a closed first mesh are not counted by Difference and
        /// Intersection
        /// </summary>
        public int SelfIntersectingPairs;
        /// <summary> edges of the result where solids touch (more than two pieces); split into manifold pairs </summary>
        public int NonManifoldEdges;
        /// <summary>
        /// triangles that could not be added to the result mesh and got copies of some of their vertices: at an edge with
        /// more than two triangles that could not be split, or at an edge they would run the same way as the triangle
        /// there (see ConflictEdges); or at a vertex that already has 32,766 triangles (a DMesh3 vertex count is a short, #1693: the triangle takes a copy of
        /// that vertex, one copy for the following ones that fit it). Expected to be 0 for closed inputs whose result has no vertex that large
        /// </summary>
        public int NonManifoldTriangles;
        /// <summary>
        /// triangles that could not be added to the result at all, not even with copies of all their vertices (a degenerate piece that no copy can make a triangle of):
        /// they are missing from Result. Expected to be 0
        /// </summary>
        public int DroppedTriangles;
        /// <summary>
        /// edges where the kept pieces cannot all be joined as neighbours that run the edge in opposite directions (two
        /// that run it the same way, or pieces left without such a neighbour around the edge), so that the result is open
        /// along the edge (and consistently oriented). Only with open inputs: where an open boundary of an input lies on an
        /// edge that other pieces meet, the jumps of the winding numbers across the pieces around the edge do not add up
        /// to zero, and no inside/outside choice for the regions around the edge fits all the pieces. 0 for closed inputs.
        /// </summary>
        public int ConflictEdges;
        /// <summary> edges where the solid touches itself and that were split per pair of triangles (see assemble) </summary>
        public int SplitNonManifoldEdges;
        /// <summary> number of patches classified (of the pieces in the arrangement, see IntersectingPairs) </summary>
        public int Patches;
        /// <summary>
        /// input triangles flipped to orient their component consistently (see Compute; 0 for consistently oriented
        /// inputs). Counted also when Compute() then fails with InconsistentOrientation (what AreaMajority would flip)
        /// </summary>
        public int ReorientedTriangles;
        /// <summary>
        /// the number of components (triangles connected across edges with two triangles, by vertex position) of the closed inputs,
        /// as oriented for the boolean, that are inside-out: the winding number of their mesh just in front of a triangle of the
        /// component (the exact signed crossings of a ray from its centroid into its front side with the other triangles of the
        /// mesh) is negative, odd or even, so that the surface is inside out there (a consistently inverted cube: 1, and its solid is
        /// empty; several copies of it in one mesh meet in every edge, so that each of their triangles is a component). Hollows
        /// stored several times or overlapping each other can have such a triangle with solid behind it; it is counted too. Computed only with CountInsideOutCells (else 0), in every Orientation mode, also on success; 0 after Orientation = ByNesting of an
        /// embedded input (the solid is then what the surface encloses). ByNesting does not change it for an input that is not
        /// embedded (SelfIntersectingPairs of its own arrangement above 0): such an input keeps its given orientation, so a
        /// consistently oriented, self-intersecting input with an inside-out part (eg a box with a face pushed through the opposite
        /// one) is counted in every mode. Exact, no tolerance; for an input that self-intersects
        /// it reads the one triangle of each component, so a component that is inside-out only in part is not seen. An
        /// overlapping or nested shell with the right orientation for the winding number (eg a cavity wall given outward: its
        /// front is inside the solid, the winding number there is 1) is not counted: that is a union, not an inversion.
        /// Not counted for an open input
        /// </summary>
        public int InsideOutCells;
        /// <summary>
        /// with CountInsideOutCells: the components whose ray found no direction in 200 attempts (not expected), so that it is not
        /// known whether they are inside-out; not part of InsideOutCells. SolidBooleanPipeline refuses them like inside-out ones
        /// </summary>
        public int InsideOutUndecided;
        // (internal, for the messages of SolidBooleanPipeline) per input of Compute(): its part of InsideOutCells (null without
        // CountInsideOutCells), and with Orientation = ByNesting the SelfIntersectingPairs of its own one-mesh arrangement (0:
        // embedded, so nesting oriented it; > 0: not embedded, the given orientation stayed; -1: not closed modulo 2, not tested);
        // null in the other modes
        internal int[] InsideOutCellsOfInput;
        // (internal, for SolidBooleanReport.InputsWithWindingOutsideZeroOne) per input of Compute(): the winding number of the closed (not sheet) input
        // is outside {0, 1} on a side of some classified piece (it overlaps itself: 2 or more, or it is inside out: -1); null before the classification
        // ran (also after a failure before it)
        internal bool[] WindingOutsideZeroOneOfInput;
        internal int[] NestingSelfIntersectingPairsOfInput;
        // tests: called with the input triangle of each component's ray before it is shot (it may throw InvalidOperationException,
        // as a ray that finds no direction does)
        internal Action<int> CountRayObserverForTests;
        /// <summary>called once Patches is known, before the patches' winding numbers: a test cancels there</summary>
        internal Action PatchesReadyForTests;
        /// <summary>called right before the loop of the pieces' open winding numbers: a test cancels there, and the loop skips every piece</summary>
        internal Action OpenWindingStartForTests;
        /// <summary>
        /// compute InsideOutCells (default false: it stays 0). It costs a welding of the closed inputs' vertices, an edge table and
        /// a component traversal at their preparation, and one exact ray per component: measured up to about 10 percent of a
        /// boolean on the largest inputs tried (800k triangles), within noise below 200k; off, there is no cost. SolidBooleanPipeline
        /// turns it on for its InsideOutInput refusal (a ConfigureBoolean callback that sets it to false again turns that refusal off)
        /// </summary>
        public bool CountInsideOutCells;
        /// <summary>
        /// remove new vertices (not input vertices) that lie exactly inside a flat region of the result or on a
        /// straight edge between two flat regions, and retriangulate there (ExactPlanarSimplify). Without it,
        /// coplanar overlapping faces leave the crossings of their edges and diagonals in the result, which
        /// repeated booleans split at again (the number of triangles grows quickly).
        /// </summary>
        public bool SimplifyFlatRegions = true;
        /// <summary> vertices removed by SimplifyFlatRegions </summary>
        public int RemovedVertices;
        /// <summary>
        /// false (default): Compute() fails with Status OpenInput for a mesh that is not closed in the winding number sense and has no
        /// role Sheet (Roles); Error names the meshes. true: such a mesh is classified by the generalized winding number, the solid
        /// where it is above 1/2 (see the class comment); an open cutting surface then usually cuts nothing, silently
        /// (OpenInputsWithoutEffect), which is why this is stated by the caller (#1211; the default was true before)
        /// </summary>
        public bool AllowOpenMeshes = false;
        /// <summary>
        /// after rounding the vertices to double, repair the self-intersections and degenerate triangles (area below
        /// 1e-12 of the squared diagonal; the diagonal of the result's largest connected component, here and below) the
        /// rounding left, by local edits checked with exact predicates on the doubles
        /// (MeshRoundingRepair: contractions of short edges, flips, tiny vertex moves, removal of closed components that
        /// keep a sliver or were edited and are tiny or thinner than RoundingMaxDisplacement (1e-5) of the diagonal, if they were thinner than
        /// 4 units in the last place of their largest coordinate, keep a defect, or had their volume changed by more than a factor 2 by the
        /// edits (#1216; a thin solid the edits left as it was stays). They are counted in Rounding.RemovedComponents and listed in
        /// Rounding.RemovedComponentInfos; a removal, for one of the last two reasons, of a component of at least 256 ulps and 1e-3 of the bound (Rounding.RemovedResolvable) makes the result not
        /// clean, so with StrictRounding the run fails. Not all of them go where an exact input is itself that thin or tiny: then every one is kept, counted in Rounding.ScaleDisparity (#985);
        /// a thin one that holds real volume for its area is kept and counted in Rounding.ScaleDisparity, not clean). Input vertices are kept
        /// where possible, and sheets that touch at duplicated vertices still touch, at the same points; vertices of
        /// different exact points that rounded to one double (a contact the rounding made, not one of the exact solid)
        /// are moved apart by a few units in the last place where that adds no defect (Rounding.InitialFalseContacts,
        /// RemainingFalseContacts; Contacts counts the positions with several vertices left). Not every case
        /// can be repaired: Compute() still succeeds (Status Success) if defects remain (unless StrictRounding); RoundingClean tells whether the
        /// result is verified free of both, Rounding has the counts. On by default (since October 2026; before, off):
        /// on the Thingi10K benchmark it makes about 1.6 times as many results clean, for about 1.2 to 1.9 times the time
        /// of the boolean (benchmarks/MeshRepairBenchmark README). Off, the new vertices are only rounded to the nearest
        /// double.
        /// </summary>
        public bool SafeRounding = true;
        /// <summary>
        /// false (default): nothing beyond the result is kept. true: Compute() also keeps, per piece of the arrangement, what the
        /// classification decided (kept, flipped, the coplanar stack and the winding numbers in front of the pieces with one), for
        /// <see cref="BooleanVolumeGradient"/>. Recording only: it changes no decision and no result; it costs memory linear in the
        /// pieces and is read after Compute() until the next one
        /// </summary>
        public bool RetainClassification = false;
        /// <summary>
        /// false (default): Compute() assembles and rounds Result as usual (Result is bit-identical to runs without SkipMeshOutput).
        /// true: stops after exact classification (and CountInsideOutCells, if enabled), skipping planar simplification,
        /// mesh assembly, SafeRounding, provenance/group re-derivation, and contact counting. Result stays null (and
        /// Rounding, ResultExactVertices, ResultProvenance, RoundingProvenance, and CertificateAssembled stay null),
        /// while Status is Success and the retained exact arrangement and classification are ready for
        /// <see cref="BooleanVolumeGradient"/>. Requires <see cref="RetainClassification"/> = true (otherwise Compute()
        /// fails immediately with Status InvalidInput).
        /// </summary>
        public bool SkipMeshOutput = false;

        /// <summary> for tests (issue 789): ExactMeshArrangement.HashSalt and SingleShard of the arrangement </summary>
        internal int ArrangementHashSalt;
        internal bool ArrangementSingleShard;
        /// <summary> for tests and the benchmark A/B: ExactMeshArrangement.PreDecideCoplanar (default true; the result is the same either way) </summary>
        internal bool ArrangementPreDecideCoplanar = true;
        /// <summary> for tests and the benchmark A/B: ExactMeshArrangement.LinearCoplanarPairs (Stage 5 Commit 4, default = true; bit-identical result) </summary>
        internal bool ArrangementLinearCoplanarPairs = true;
        /// <summary> for tests and the benchmark A/B: ExactMeshArrangement.LinearProxyCostRatio (the path choice of the proxy path; 0: every plane with a large component is put up; the result is the same either way) </summary>
        internal int ArrangementLinearProxyCostRatio = ExactMeshArrangement.DefaultLinearProxyCostRatio;
        /// <summary> for tests: ExactMeshArrangement.ParallelProxySelfJoin (#2313; the result is the same either way) </summary>
        internal bool ArrangementParallelProxySelfJoin = true;
        /// <summary> coplanar pairs the arrangement decided without clipping (ExactMeshArrangement.PreDecidedPairs) </summary>
        internal int ArrangementPreDecidedPairs;
        /// <summary>
        /// per mesh (null: none): caller-supplied superset of raw (ta, tb) self-intersecting non-degenerate triangle
        /// ID pairs of the corresponding input mesh, forwarded to ExactMeshArrangement only when prepare_inputs kept
        /// the same mesh instance (inputs[m] == prepared[m].Source, reference equality). Persists across repeated
        /// Compute() calls on the same instance; the caller must ensure each supplied list matches the current
        /// contents of the corresponding input mesh (update or clear PrecomputedSelfPairs if the mesh is mutated).
        /// </summary>
        internal IReadOnlyList<Index2i>[] PrecomputedSelfPairs;
        /// <summary> diagnostic for tests: number of meshes whose self-pairs came from PrecomputedSelfPairs in the last Compute() </summary>
        internal int ArrangementUsedPrecomputedSelfPairs;
        /// <summary>
        /// SafeRounding's tolerance far from the origin (MeshRoundingRepair.UlpFactor, AbsoluteTolerance): beyond
        /// RoundingMaxDisplacement of the diagonal, up to this many units in the last place of the largest coordinate, or this absolute
        /// distance (docs/internal/design/SAFE_ROUNDING.md section 5)
        /// </summary>
        public double RoundingAbsoluteTolerance = 0;
        internal double RoundingUlpFactor = 256;
        /// <summary>
        /// SafeRounding's relative bound (MeshRoundingRepair.MaxDisplacement): the longest edge contracted and the
        /// farthest the surface moves, relative to the diagonal of the largest connected component (not of the
        /// bounding box of all: a small part far away does not widen it). (A larger value also switches off sooner
        /// what applies where the coordinates are coarse: there the ulp term must exceed this one)
        /// </summary>
        public double RoundingMaxDisplacement = 1e-5;
        /// <summary>
        /// SafeRounding's degenerate area (MeshRoundingRepair.DegenerateArea, default 1e-12 of the squared diagonal, as
        /// MeshRobustRepair.NotCleanReason). Internal: MeshMiteredOffset lowers it for small offsets, whose arrangement keeps
        /// d-sized pieces on flat faces that its coplanar cleanup removes afterwards (#2145); its final check keeps 1e-12.
        /// It sets the repair's degenerate area only; whether an input is thin or tiny (KeepWhenEmptied) is judged at 1e-12.
        /// </summary>
        internal double RoundingDegenerateArea = 1e-12;
        /// <summary> above 0: RoundingDegenerateArea is relative to this diagonal, not to that of the result (which is judged as a part of something larger) </summary>
        internal double RoundingDegenerateDiagonal = 0;
        /// <summary>
        /// SafeRounding's effort budget (MeshRoundingRepair.MaxPairTests): no edit is evaluated once the effort of its
        /// evaluations exceeds it (the exact triangle pair tests made plus the box neighbours enumerated divided by 16, #2380; grown with the initial defects by up to 4 times, RoundingPairTestsDefectScale / RoundingPairTestsMaxGrowth, and added per part of the mesh that holds defects, #2763: MeshRoundingRepair.PairTestsMaxParts, PairTestsPartTriangles). Past it, the repair stops editing (Rounding.EvaluationLimitReached) and the result is valid with the
        /// defects left counted; it bounds the time on inputs it cannot repair. Default 5M
        /// </summary>
        public long RoundingMaxPairTests = 5000000;
        /// <summary> SafeRounding's growth of the budget with the defects (MeshRoundingRepair.PairTestsDefectScale) </summary>
        internal double RoundingPairTestsDefectScale = 20000;
        /// <summary>
        /// SafeRounding retry (#2641): where the repair ends with a few degenerate triangles (1 to 5), no intersecting pair, no contact and no stop on its
        /// effort limit, it is run again from the same exact result with another edit order (MeshRoundingRepair.OrderVariant 1, 2, 3), at most this many
        /// times (0 to 3), and the first clean result is taken. Off (0) by default: without it the repair is as before, bit for bit. With the option on, every
        /// boolean keeps a copy of the exact result before its repair (memory and copy time, also for the ones that succeed); the retries themselves cost up to
        /// three more repairs, on the refusals only. An accepted retry moves vertices by at most MaxLength, so the volume differs from the unrepaired result's by
        /// at most MaxLength times its area. A different order is still deterministic and 2^k scale invariant
        /// </summary>
        public int RoundingRetryOrders = 0;
        // the same orders for the last run of a caller that has already been refused (MeshMiteredOffset, #2764): after a repair with every stage, the joint sample
        // for degenerate triangles included, and with every stage in each of them. Not together with RoundingRetryOrders, which leaves that sample out
        internal int RoundingLastOrders = 0;
        // (there the number of degenerate triangles left says less: every order has the joint sample, which takes them one by one)
        const int LastOrdersMostDegenerate = 20, RetryMostDegenerate = 5;
        /// <summary>
        /// SafeRounding's last resort for a crossing, or a contact the rounding made, that is left after everything else (MeshRoundingRepair.ConflictSearch,
        /// #2978: thin sheets of nearly coplanar inputs), and for a degenerate triangle left with it or (without RoundingRetryOrders) alone. It runs only where the result would not be rounding clean, so a clean result is the same with
        /// and without it, bit for bit. null (the default): on with StrictRounding, where a result that is not clean is a failure, and off without it, so
        /// that no clean result depends on it; set it to true to have it there too. false also switches off the last step for sheets left crossed in an edge where
        /// the solid touches itself (#3379), which is on with null, StrictRounding or not: several points around the edge are moved at once, each within the bound,
        /// and where that is not enough the exact result is repaired again without the edits that cross sheets. Operations of the library that answer a boolean that is
        /// not clean with a step of their own (a grid, another run, another method) set it to false for that boolean, so that their results stay the same
        /// </summary>
        public bool? RoundingConflictSearch = null;
        /// <summary>
        /// SafeRounding's cure for a result that everything else leaves unclean, mostly one with open edges
        /// (MeshRoundingRepair.MovePointsAtOpenEdges, #3913): crossings, degenerate triangles and crossed contacts are removed by moving points, also those at open edges, which the
        /// repair otherwise keeps, within RoundingMaxDisplacement; triangles with two corners at one exact point are taken out. It comes after every other step (RoundingRetryOrders,
        /// RoundingLastOrders, the cure of crossed contacts), with the searches of RoundingConflictSearch for what it leaves. A result that is clean without it is the same with it, bit for
        /// bit; one that stays unclean can have fewer defects. A result whose parts are all thinner than the rounding stays as it is without it (#4715): no move makes that clean. null (the default, #4491): on, unless RoundingConflictSearch is false. Set it to false where a rim must keep
        /// its points exactly: no point at an open edge moves then
        /// </summary>
        public bool? RoundingLeftoverCure = null;
        bool leftover_cure_on { get { return RoundingLeftoverCure ?? RoundingConflictSearch != false; } }
        /// <summary> the work limit of RoundingLeftoverCure (MeshRoundingRepair.OpenEdgeMaxPairTests), on top of RoundingMaxPairTests: most of the time of a cure that fails </summary>
        public long RoundingLeftoverCureMaxPairTests = 300000;
        // for tests (#2641): >= 0 sets MaxPasses of the first repair (a handicap, so that the first run ends with defects and the retry runs)
        internal int FirstRepairMaxPassesForTests = -1, RetryMaxPassesForTests = -1, RetryRunsForTests;
        // (tests) the other orders of the last run that make no pass, one bit per number: so that a later one is the first clean one (#3697)
        internal int LastOrdersWithoutPassForTests;
        internal double FirstRepairMaxDisplacementForTests = -1, RetryMaxDisplacementForTests = -1;
        // for tests (#2978): the orders of the retries as they ran, negative for a run with the conflict search; and the orders (bits 1..3) whose run without it counts as
        // one that left a crossing
        internal readonly List<int> RetryOrdersForTests = new List<int>();
        internal int RetryCrossingLeftForTests = 0;
        /// <summary> its ceiling, as a factor of RoundingMaxPairTests (MeshRoundingRepair.PairTestsMaxGrowth) </summary>
        internal double RoundingPairTestsMaxGrowth = 4;
        /// <summary>
        /// SafeRounding within the relative bound only (no ulp or absolute term); if its result is not clean, Compute()
        /// fails with Status RoundingNotClean instead of returning a result with defects (Result null; Rounding and
        /// ResultExactVertices stay set, for the diagnosis). Off by default. Not strict, where the coordinates are coarse
        /// (see RoundingUlpFactor), input vertices may move within the bound like the others.
        /// </summary>
        public bool StrictRounding = false;
        /// <summary>
        /// with StrictRounding: a rounding whose only blemish is removed components that their coordinates resolve (Rounding.RemovedResolvable) is
        /// accepted where each of them was no thicker than this (and no thicker than Rounding.MaxLength, the bound of the rounding's drift):
        /// thickness 2 |V| / A before the edits, RemovedComponentInfo.MeasuredThickness, with a positive area; a component that was not measured before the edits is never accepted. The volume lost is then at most this thickness times half the area of
        /// what was removed (a tetrahedron between near-coincident offset faces). Any other defect still fails. 0 (default)
        /// accepts nothing. The accepted removals are counted in Counts["rounding_accepted_removed"], AcceptedRemovedVolume holds their summed
        /// volume, and RoundingClean stays true (owner 2026-12-12, #2642; MeshMiteredOffset sets 1e-5 of its distance in its last run).
        /// </summary>
        public double AcceptThinRemovedThickness = 0;
        /// <summary> the summed |volume| (before the edits) of the removed components that AcceptThinRemovedThickness accepted, else 0 </summary>
        public double AcceptedRemovedVolume;
        // with StrictRounding: a degenerate triangle left by the rounding is accepted where it is a triangle of an input, unchanged, and not degenerate for that input alone
        // (MeshRoundingRepair.DegenerateLeftFromInputs, #1786); removed components beside it need AcceptThinRemovedThickness. RoundingClean is false then
        internal bool AcceptInputDegenerates = false;
        // the triangles that AcceptInputDegenerates accepted
        internal int AcceptedInputDegenerates;
        bool roundingAcceptedThin;
        /// <summary> the repair run by SafeRounding (its counts), or null </summary>
        public MeshRoundingRepair Rounding;
        /// <summary>
        /// SafeRounding ran and its result has no self-intersections, no degenerate triangles and no contacts made by the
        /// rounding (exact check; contacts at duplicated vertices of one exact point, where solids touch, are not
        /// intersections; vertices of different exact points that the rounding put at one position are, until the repair
        /// separates them). False with Status Success means that defects remain (Rounding.RemainingIntersections,
        /// RemainingDegenerate, RemainingFalseContacts, RemainingCrossedContacts: sheets that cross in an edge where the solid touches itself, #3379),
        /// that a part was kept that the repair took as too thin (Rounding.ScaleDisparity; without any defect left, but its volume can be many times the exact
        /// one, Rounding.VolumeChange), that a part was removed that its coordinates resolve (Rounding.RemovedResolvable), or that the scale or the coordinates are
        /// outside the range of the repair (ScaleNotFinite, OutsideRange). Rounding.NotCleanReason says which.
        /// It says nothing about the orientation of the components: a closed sliver of the exact result whose thickness is below
        /// the resolution of its coordinates can come out of the rounding inside out (the volume of its doubles is negative). It
        /// meets nothing and has no degenerate triangle, so RoundingClean is true, and MeshRobustRepair.NotCleanReason(Result)
        /// says "inside-out components". The repair removes such a residue only where it is tiny and enclosed by nothing, and only
        /// when it ran its removal at all (it found or edited something); a thin one is kept, because it may be a real foil with
        /// the wrong orientation (MeshRoundingRepair.remove_tiny_components, #1067). Seen at coarse coordinates (eg millimetre
        /// parts at UTM coordinates) and with inputs a few units in the last place apart
        /// (docs/research/EXACT_BOOLEAN_FUZZ_2026-11.md, section 5.1). Where the orientation matters, check NotCleanReason too.
        /// </summary>
        public bool RoundingClean { get { return Rounding != null && (Rounding.IsClean || roundingAcceptedThin); } }

        /// <summary>
        /// positions in Result where two or more vertices lie: where the solid touches itself (at a point, or along an edge
        /// split into manifold pairs, see the class comment), plus contacts the rounding made and SafeRounding left
        /// (Rounding.RemainingFalseContacts), plus the copies of a vertex that has more than 32,766 triangles in the result (a DMesh3 vertex count is a short, #1693;
        /// the copy is a seam: NonManifoldTriangles counts its triangles). Result is manifold with its duplicated vertices; welded by position (eg
        /// written to STL and read back) it is not manifold there. 0 for a result without contacts
        /// </summary>
        public int Contacts;
        /// <summary>
        /// compute ResultExactVertices: the exact coordinates of the result's vertices, before they are rounded
        /// </summary>
        public bool ComputeExactVertices = false;
        /// <summary>
        /// if ComputeExactVertices: per vertex id of Result, its exact (rational) coordinates in the input's
        /// coordinate system; Result's coordinates are these rounded to the nearest double, except the vertices that split
        /// edges where solids touch: their entries are the exact midpoints of the edges, their coordinates the midpoints
        /// of the rounded ends (which can differ from the rounded exact midpoint by an ulp). With SafeRounding (the default)
        /// the entries are those before the repair, for the vertex ids that remain: the repair moves some vertices (the surface by at most
        /// RoundingMaxDisplacement of the diagonal, see Rounding.VolumeChange for the volume), so that their entries no longer round to Result's coordinates. A vertex
        /// that RoundingLeftoverCure adds is a copy of another one and has its entry. Set SafeRounding = false where the
        /// rounded exact coordinates are needed.
        /// </summary>
        public ExactPoint3[] ResultExactVertices;
        /// <summary>
        /// When true (default false), Result enables TriangleGroups and every output triangle carries the group id of
        /// its supporting input triangle (0 for inputs without TriangleGroups), plus GroupOffsets[meshIndex] if set.
        /// Both RegionClipping and ExactPlanarSimplify preserve boundaries between different output groups so material
        /// or CAD face seams are never merged across. Bit-identical to the default path when false.
        /// </summary>
        public bool PreserveTriangleGroups = false;
        /// <summary>
        /// Optional per-input integer offset added to each input mesh's triangle group id when PreserveTriangleGroups is
        /// true (indexed by input mesh index; entries past the array length default to 0). Useful when multiple inputs
        /// share overlapping group id ranges (for example 0..5 on two boxes) and should stay distinct in Result.
        /// </summary>
        public int[] GroupOffsets;
        /// <summary>
        /// When true (default false), Compute() populates <see cref="ResultProvenance"/> with per-triangle
        /// (MeshIndex, SourceTriangle, Reversed) provenance. This can change the triangles of Result (more of them where
        /// inputs have flat regions; <see cref="TrackSources"/> does not): ExactPlanarSimplify keeps each input triangle in its own
        /// simplification group so every output triangle's vertices lie on its cited source triangle (up to rounding
        /// drift); triangles locally edited by SafeRounding are re-derived to their nearest pre-rounding source triangle.
        /// </summary>
        public bool TrackFaceProvenance = false;
        /// <summary>
        /// Per-triangle provenance of Result, indexed by Result triangle id (length Result.MaxTriangleID); unused
        /// triangle ids hold <see cref="TriangleProvenance.None"/>. Null unless TrackFaceProvenance is true and
        /// Compute() succeeded.
        /// </summary>
        public TriangleProvenance[] ResultProvenance { get; private set; }
        // (for SolidBooleanPipeline's OnlyThinComponents path: provenance of Rounding.Mesh even when StrictRounding cleared Result/ResultProvenance)
        internal TriangleProvenance[] RoundingProvenance;
        // Sources of the rounding's mesh, also when Compute() then fails with RoundingNotClean (SolidBooleanPipeline keeps such a mesh)
        internal SourceMap RoundingSources;
        /// <summary>
        /// per input mesh: winding numbers exact (closed mesh, after flipped triangles are reoriented) or generalized
        /// (open mesh)
        /// </summary>
        public bool ExactWindingA, ExactWindingB;
        /// <summary> the same for every input mesh (in the order of Meshes, or A, B), after Compute() </summary>
        public bool[] ExactWinding;
        /// <summary>
        /// after Compute(): the open inputs (indices as in Meshes, or 0 and 1 for A and B, ascending) that enclose nothing where it would
        /// count. An input is listed if it is classified by the generalized winding number (ExactWinding false, not a Sheet), the
        /// result at one of its pieces would depend on it (the operation there is true with the input's winding number 1 and
        /// false with 0, or the reverse, given the other inputs: for a Difference, a piece of a tool inside the first mesh and outside
        /// the other tools), and yet the result is the one of an input that encloses nothing: no piece's decision changes when the
        /// input's winding number is taken as 0. The typical case is an open cutting surface used as the tool of a Difference
        /// without the role Sheet: its generalized winding number usually stays below 1/2, so it cuts nothing and the result is the
        /// first mesh, with Status Success (#1211). Each listed input is one that encloses nothing by itself: for the tool of a
        /// Difference or an operand of a Union the result is the one without it; for an operand of an Intersection or the first mesh
        /// of a Difference the result is empty. Two listed inputs can still have an effect together (the same open tool given twice:
        /// either could be left out, not both). Decided with the integers of the classification, no tolerance. An open input that
        /// changes the result is not listed, also where the change is wrong (pieces kept where its generalized winding number
        /// crosses 1/2: the result is then usually not closed, which the list does not say): the list does not say that the
        /// result is right. Empty with a WindingPredicate (not evaluated), when no input is open (so always with the default
        /// AllowOpenMeshes = false, which refuses such an input), when Compute() fails, and before it
        /// </summary>
        public IReadOnlyList<int> OpenInputsWithoutEffect { get { return openWithoutEffect; } }
        List<int> openWithoutEffect = new List<int>();
        // the list of the classification of the running Compute(), until it succeeds
        List<int> classifiedWithoutEffect = new List<int>();
        // for tests: use generalized winding numbers also for closed meshes
        internal bool ForceGeneralizedWinding = false;
        // open meshes with fewer boundary segments than this are classified by the Antipodal Method (an exact ray and a
        // sum over the boundary segments, Martens, Trettner, Bessmeltsev 2026), the others by fast winding numbers.
        // 20000 (owner 2026-11-12, option A, with the cap of the review of #766): with L2's carried threshold (T5, #675)
        // Antipodal was faster on 7 of the 10 slow open models (323 vs 595 s; at most 6007 segments) and right where fast
        // winding numbers were wrong (the reference check of #675: 117959 1818 pieces, 122796 43); its cost grows with the
        // boundary segments times the boundary sums, so a soup (every edge a boundary edge) of 75k triangles took 183 s
        // against 2.0 s with fast winding numbers (docs/OPERATIONS.md). The hierarchical boundary sum (lever 1,
        // docs/internal/design/EXACT_BOOLEAN_ANTIPODAL_HIERARCHICAL.md) may lift it. Formerly 1000; for tests
        internal int AntipodalMaxBoundarySegments = 20000;
        // and only open meshes with fewer input triangles than this (the exact ray's cost grows with the mesh, the fast
        // winding number's about with its logarithm). No limit by default (option A, as above; the boundary cap bounds the
        // cost of the sums); formerly 100000, from the A/B of the 21 open models before T5 (benchmarks/BooleanComparison/perf,
        // #539); for tests
        internal int AntipodalMaxTriangles = int.MaxValue;
        // the early-out of Difference and Intersection (T3a; active zones, Rossignac and Voelcker 1989): their result lies
        // inside the first mesh (Intersection: inside every mesh), so where it is closed, triangles of the other meshes
        // wholly outside it are culled from the arrangement (ExactMeshArrangement.CullOutsideOf; the same exact solid);
        // for tests
        internal bool CullOutsideA = true;
        // (#3507) the cull and the cell graph exclude each other: the cell graph needs every wall. Where the culled run would
        // cast one ray per patch and those rays cost more than CullDropSidesPerPiece plane sides per arrangement piece (long
        // triangles and many patches: n-ary intersections), Compute() drops the cull and runs again with the cell graph
        // (CullDropped). The result is the same, bit for bit, either way; the choice reads counts only. Not with MaxPieces:
        // the arrangement without the cull has more pieces and could exceed it. For tests
        internal long CullDropSidesPerPiece = 100;
        // (#3507) what one triangle or box pair left out by the cull costs the run without it, in plane sides (measured about
        // 0.6 us against 30 ns)
        internal const long CullLeftOutSides = 20;
        internal bool CullDropped;
        bool dropCull;
        // for tests and benchmarks: per input mesh after Compute, the number of its boundary segments (BoundarySegments),
        // -1 for a mesh with exact winding numbers, -2 for an open mesh with AntipodalMaxTriangles triangles or more (not
        // counted: it goes to fast winding numbers whatever its boundary)
        internal int[] OpenBoundarySegments;
        // for tests and benchmarks: keep, per arrangement piece (Arrangement.Output), the thresholded winding numbers of the
        // open meshes in front of it (pairs mesh, value; null for a piece that is not a representative), in
        // OpenWindingPerPiece after Compute
        internal bool RecordOpenWinding = false;
        internal int[][] OpenWindingPerPiece;
        /// <summary>
        /// L1 of the tail case (docs/design/EXACT_BOOLEAN_TAIL_55928.md, section 2): the open meshes on the Antipodal path
        /// decided per patch where a certified bound on the winding number's variation over the patch keeps every piece's
        /// threshold that of the patch's first piece (the same thresholds as per piece; off: per piece, for A/B tests). Used
        /// only without L2 (TracedOpenWinding false): the bit-identical mode
        /// </summary>
        internal bool PerPatchOpenWinding = true;
        /// <summary> tests: evaluate the pieces of a patch decided per patch as well and count the differences (PerPatchMismatches, 0) </summary>
        internal bool VerifyPerPatchOpenWinding = false;
        internal long PerPatchMismatches;
        /// <summary>
        /// L2 of the tail case (docs/design/EXACT_BOOLEAN_TAIL_55928.md, section 3): within each input triangle, the open
        /// meshes on the Antipodal path are evaluated at one piece with its own ray and at the others with that ray's far
        /// point, their crossing counts carried from piece to piece by exact short-segment and boundary tests instead of a
        /// ray each (off: one ray per piece, for A/B tests)
        /// </summary>
        internal bool TracedOpenWinding = true;
        /// <summary>
        /// T5 (docs/internal/design/EXACT_BOOLEAN_T5_CROSS_CARRY.md): L2's tracing over clusters of edge-adjacent input triangles of
        /// one mesh, the crossing count also carried between pieces of different input triangles (off: within each input
        /// triangle, for A/B tests)
        /// </summary>
        internal bool TracedAcrossEdges = true;
        /// <summary>
        /// #2409 lever 1: carry L2's threshold across safe interior edges (same mesh, non-constraint, global valence 2,
        /// no coplanar stack, opposite half-edge directions, no culled triangles) using the certified Biot-Savart
        /// midpoint-to-centroid step bound with lazy chi replay (V1-full: preserves the materialized ancestor chain's
        /// far points/re-seeds and bit-identical output; off: carried_crossings on every step, for A/B tests)
        /// </summary>
        internal bool TracedSurfaceCarry = true;
        /// <summary>
        /// #2409 B1: carried_crossings' CrossingGrid keeps a candidate only where the 2D segment U ∩ plane(t) (padded by the
        /// error bounds of its ends) can meet the step's box, not where U's clipped box does (bit-identical output; off: the
        /// box test alone, for A/B tests; also off with DisableFilters)
        /// </summary>
        internal bool CrossingFootprint = true;
        /// <summary> #2409 B1: count the candidates the footprint dropped and passed (FootprintDropped, FootprintPassed; for tests and benchmarks, off: no shared counter in the hot path) </summary>
        internal bool CountFootprint;
        /// <summary> #2409 B1 (tests): every step of carried_crossings also runs on all box candidates of the grid, and throws where the filtered step's crossings or degenerate flag differ </summary>
        internal bool VerifyCrossingFootprint;
        /// <summary>
        /// #2409 lever 1: surface carry is disabled for an open mesh whose boundary segment count exceeds this cap
        /// (defaults to 20000, matching AntipodalMaxBoundarySegments, so raising AntipodalMaxBoundarySegments cannot
        /// push surface carry past the ns &lt;= 20000 regime where the non-hypot summation bound stays well below 1e-6)
        /// </summary>
        internal int SurfaceCarryMaxBoundarySegments = 20000;
        /// <summary> T5: a cluster is closed once it holds this many pieces (the unit of parallel work) </summary>
        internal int TraceClusterPieces = 1 << 10;
        /// <summary> T5: a step across an edge only into a block of at most this many pieces (larger ones: their own reference) </summary>
        internal int TraceCrossMaxPieces = 4;
        // lever 1 (docs/internal/design/EXACT_BOOLEAN_ANTIPODAL_HIERARCHICAL.md): the Antipodal boundary sum over a tree of the boundary
        // chains, far clusters by their chord and dipole, used only where its certified interval decides the threshold of
        // the full sum (the same result, bit for bit); its opening angle, and the smallest boundary that gets a tree; for tests
        internal bool AntipodalHierarchical = true;
        internal double AntipodalTheta = 0.35;
        internal int AntipodalTreeMinSegments = 1000;
        /// <summary>
        /// #2409 lever 2: exit the 20-ray retry loop of antipodal_front_winding early where antipodal_min_bound
        /// proves no ray direction can meet the 1e-6 bound (and skip WideBound where no ray can meet tol &lt;= 0.4 hypot
        /// or WideBound); bit-identical output and antipodal_undecided / antipodal_wide / antipodal_unresolved /
        /// antipodal_fast_winding / antipodal_snapped / antipodal_hierarchical counters (only skipped-work counters
        /// antipodal_hierarchical_fallbacks and winding_plane_sides decrease; off: always cast all 20 rays, for A/B tests)
        /// </summary>
        internal bool AntipodalEarlyExit = true;
        /// <summary> T5: blocks of few pieces share the frame of the triangle they are reached from (off: one per triangle, for tests) </summary>
        internal bool TraceShareFrames = true;
        /// <summary>
        /// #1047: the coplanar stacks test a piece only against the coplanar triangles whose boxes meet its box (off: against
        /// all of its source's coplanar triangles, for A/B tests; the same stacks)
        /// </summary>
        internal bool CoplanarBoxFilter = true;
        /// <summary>
        /// #1630: the coplanar stacks of the pieces of an input triangle with at least CoplanarWalkMinCoplanar coplanar triangles and CoplanarWalkMinPieces pieces
        /// are carried from piece to piece across the edges they share (one exact scan for the first piece, then only the coplanar triangles whose boundary the crossed
        /// edge lies on are tested again) instead of a scan per piece; the same stacks in the same order (docs/design/COPLANAR_FAN_DIAGNOSIS.md, COPLANAR_PROPAGATION.md).
        /// False: the scan of every piece, for A/B tests; 0 and 0 walk every source with coplanar triangles.
        /// Under RegionClipping the sources with ghost segments take the scan (#3085, ExactMeshArrangement.HasGhostClips)
        /// </summary>
        internal bool CoplanarWalk = true;
        internal int CoplanarWalkMinCoplanar = 16, CoplanarWalkMinPieces = 8;
        /// <summary> #1047: L2's exact sides of a piece's centroid, per triangle and piece, computed once per cluster (off: per test, for A/B tests) </summary>
        internal bool MemoTracedSides = true;
        /// <summary> tests: keep the coplanar stack of every piece (StacksPerPiece; null for a piece without one) </summary>
        internal bool RecordStacks = false;
        internal List<int>[] StacksPerPiece;
        /// <summary> tests: evaluate the traced pieces directly as well and count the different thresholds (TracedMismatches) </summary>
        internal bool VerifyTracedOpenWinding = false;
        internal long TracedMismatches;
        /// <summary> tests (VerifyTracedOpenWinding): per differing threshold, the direct value's distance to the nearest half-integer </summary>
        internal List<double> TracedMismatchMargins;
        /// <summary>
        /// #2409 R1: early classification and culling of connected open-input regions that have finite Biot-Savart
        /// gradient bound against every open partner they discard on. Output is identical wherever master's evaluation
        /// of the culled pieces is certified (with the rim-branch exception where master might fall back to WideBound
        /// or FastWinding for a piece of a culled triangle).
        /// </summary>
        internal bool CullOpenRegions = true;
        internal int OpenRegionCulled;
        internal int OpenRegionCullEvaluations;
        internal bool R1FallbackTriggered;
        bool antipodalPrepared;
        bool[] r1CulledBy;
        bool r1FallbackNoCull;
        /// <summary> #2409 (lever 3, tests): number of patch_winding evaluations executed in classify </summary>
        internal long PatchWindingEvaluated;
        // for tests: triangles per batch of the arrangement's candidate pair search
        internal long CandidateBatchSize = 1 << 24;
        // for tests: no floating-point filters in the arrangement
        internal bool DisableFilters = false;
        // for tests: all exact points of the arrangement as BigInteger (ExactMeshArrangement.FixedWidthPoints)
        internal bool FixedWidthPoints = true;
        // for tests: the triangulation's local filter (ExactMeshArrangement.LocalFilters; the same results without it)
        internal bool LocalTriangulationFilters = true;
        // 4A-1 (docs/internal/design/EXACT_MESH_PARTITION.md §2): patch-level cell-graph DFS activation thresholds and diagnostics.
        // Defaults to >= 2 closed meshes and >= 64 patches (binary < 64 patches stays on per-patch, #1047); tests can lower
        // both to exercise N >= 1 or set CellGraphMinMeshes = int.MaxValue to force per-patch ray casting.
        internal int CellGraphMinMeshes = 2;
        internal int CellGraphMinPatches = 64;
        internal bool CellGraphChainDedup = true;
        internal bool UsedCellGraph;
        internal int CellGraphPatches, CellGraphCells, CellGraphAnchorRays, CellGraphChainReused, CellGraphFastCase1, CellGraphFastCase2, CellGraphRadialFallbacks;
        // for tests: keep per-triangle Segments/Points/Partners/Aliases on closed-mesh booleans after triangulation
        internal bool KeepArrangementTouch;
        // for tests: the arrangement of the last Compute
        internal ExactMeshArrangement Arrangement { get { return arr; } }
        // for tests (the certifying checker, tests/geometry3Sharp.Tests/Harness/BooleanCertificate.cs): keep what the
        // classification decided, per arrangement piece (Arrangement.Output): the winding numbers of all meshes in front of
        // each piece it classified (dense, one entry per mesh; null for the pieces it did not: coplanar copies output from
        // another triangle), keep and flip; and a copy of the result before SafeRounding (vertex ids as in Result then).
        // Recording only: it changes no decision
        internal bool RecordCertificate = false;
        internal int[][] CertificateFront;
        internal bool[] CertificateKeep, CertificateFlip;
        internal DMesh3 CertificateAssembled;
        /// <summary> time per phase, for diagnostics </summary>
        public Dictionary<string, long> PhaseMilliseconds = new Dictionary<string, long>();
        // tests: the comparer of PhaseMilliseconds in the next Compute (null: the default one). It is asked when a phase is written, so a test can
        // act at the end of a phase, on the thread of Compute (Harness/CancelAtLap.cs)
        internal IEqualityComparer<string> PhaseNamesForTests;
        /// <summary> sizes of the intermediate results, for diagnostics </summary>
        public Dictionary<string, long> Counts = new Dictionary<string, long>();
        /// <summary> bytes allocated per phase (by all threads; 0 on netstandard2.0), for profiling </summary>
        internal Dictionary<string, long> PhaseAllocatedBytes = new Dictionary<string, long>();


        /// <summary> set up the boolean of meshes a and b; call Compute() to run it </summary>
        public ExactMeshBoolean(DMesh3 a, DMesh3 b, Operations op)
        {
            MeshA = a; MeshB = b; Operation = op;
        }

        /// <summary>
        /// set up an operation on any number of meshes in one arrangement: union (inside any), intersection
        /// (inside all) or difference (inside the first and none of the others); call Compute() to run it
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        public ExactMeshBoolean(IEnumerable<DMesh3> meshes, Operations op)
        {
            Meshes = new List<DMesh3>(meshes ?? new DMesh3[0]);
            Operation = op;
        }

        /// <summary>
        /// set up the solid of a winding number predicate over any number of meshes (see WindingPredicate), eg
        /// AtLeast(2) for the points inside at least two of the meshes; call Compute() to run it
        /// </summary>
        public ExactMeshBoolean(IEnumerable<DMesh3> meshes, Func<int[], bool> windingPredicate)
            : this(meshes, Operations.Union)
        {
            WindingPredicate = windingPredicate;
        }

        /// <summary>
        /// A ∩ B_i for every body B_i, each a separate boolean of a and bodies[i] (the same result, bit for bit, as
        /// new ExactMeshBoolean(a, bodies[i], Operations.Intersection).Compute() with the same configuration), computed in
        /// parallel over the bodies; a's input check and orientation are done once. Result i is null where that boolean
        /// fails (status[i], if given, says why; a null a fails every boolean with InvalidInput, as a separate boolean
        /// would). configure, if given, is applied to every boolean before it is computed (eg SafeRounding); it runs in
        /// parallel and must not depend on the order. An open a or body is refused with the defaults (status OpenInput, a null
        /// result; an open a fails every boolean): configure can set AllowOpenMeshes. For a closed terrain solid or part against many
        /// small bodies most of a lies outside each body and is left out of its arrangement (Counts["t3a_culled"]).
        /// </summary>
        /// <exception cref="ArgumentNullException">bodies is null</exception>
        /// <exception cref="ArgumentException">status is shorter than bodies</exception>
        /// <exception cref="Exception">an exception thrown by a boolean (or by configure) is rethrown after all booleans
        /// ran, the one of the lowest index; no results are returned then</exception>
        public static DMesh3[] IntersectEach(DMesh3 a, IReadOnlyList<DMesh3> bodies, Action<ExactMeshBoolean> configure = null,
            BooleanStatus[] status = null)
        {
            return each(a, bodies, Operations.Intersection, configure, status);
        }

        /// <summary>
        /// A − B_i for every body B_i, each a separate boolean of a and bodies[i] (the same result, bit for bit, as
        /// new ExactMeshBoolean(a, bodies[i], Operations.Difference).Compute() with the same configuration), computed in
        /// parallel over the bodies; a's input check and orientation are done once. Result i is null where that boolean
        /// fails (status[i], if given, says why); configure, a null a and exceptions as in IntersectEach. Each result holds
        /// all of a outside the body, so the work per body does not shrink with the body's size as it does for
        /// IntersectEach.
        /// </summary>
        /// <exception cref="ArgumentNullException">bodies is null</exception>
        /// <exception cref="ArgumentException">status is shorter than bodies</exception>
        /// <exception cref="Exception">an exception of a boolean (or of configure), rethrown as in IntersectEach</exception>
        public static DMesh3[] DifferenceEach(DMesh3 a, IReadOnlyList<DMesh3> bodies, Action<ExactMeshBoolean> configure = null,
            BooleanStatus[] status = null)
        {
            return each(a, bodies, Operations.Difference, configure, status);
        }

        // the booleans of IntersectEach / DifferenceEach: in parallel over the bodies, each with its loops serial when there
        // are at least as many bodies as cores (no nested parallelism), else one after the other with their parallel loops;
        // the results by index (no reduction; the booleans are independent and deterministic either way). An exception of
        // a boolean is rethrown after the loop, the one of the lowest index
        static DMesh3[] each(DMesh3 a, IReadOnlyList<DMesh3> bodies, Operations op, Action<ExactMeshBoolean> configure, BooleanStatus[] status)
        {
            if (bodies == null)
                throw new ArgumentNullException(nameof(bodies));
            if (status != null && status.Length < bodies.Count)
                throw new ArgumentException("status must have a slot per body", nameof(status));
            var results = new DMesh3[bodies.Count];
            var errors = new Exception[bodies.Count];
            // (read once, as the booleans read it; one with ReadOneSide off prepares a doubled a itself)
            gs.DoubledPartsReading reading = a == null ? null : new gs.DoubledPartsReading(a, true);
            PreparedInput first = a == null ? null : prepare_input(reading.Mesh);
            Action<int> one = (i) => {
                try {
                    var b = new ExactMeshBoolean(a, bodies[i], op) { PreparedFirst = first, FirstReading = reading };
                    configure?.Invoke(b);
                    b.SkipMeshOutput = false;
                    b.Compute();
                    // (not kept on an instance that configure may have kept: a later Compute after a changed a must not
                    // use this preparation)
                    b.PreparedFirst = null;
                    b.FirstReading = null;
                    results[i] = b.Result;
                    if (status != null)
                        status[i] = b.Status;
                } catch (Exception e) {
                    errors[i] = e;
                }
            };
            if (bodies.Count >= Environment.ProcessorCount && bodies.Count > 1)
                gParallel.ForRange(bodies.Count, (i) => {
                    bool serial = gParallel.SerialOnThisThread;
                    gParallel.SerialOnThisThread = true;
                    try {
                        one(i);
                    } finally {
                        gParallel.SerialOnThisThread = serial;
                    }
                });
            else
                for (int i = 0; i < bodies.Count; ++i)
                    one(i);
            foreach (Exception e in errors)
                if (e != null)
                    System.Runtime.ExceptionServices.ExceptionDispatchInfo.Capture(e).Throw();
            return results;
        }

        /// <summary>
        /// predicate for WindingPredicate: inside at least k of the meshes (winding number positive). k = 1 is the
        /// union, k = number of meshes the intersection, a larger k gives an empty result; k &lt;= 0 is true
        /// everywhere (no surface between inside and outside: an empty result).
        /// </summary>
        public static Func<int[], bool> AtLeast(int k)
        {
            return (w) => {
                int count = 0;
                for (int i = 0; i < w.Length; ++i)
                    if (w[i] > 0 && ++count >= k)
                        return true;
                return k <= 0;
            };
        }

        /// <summary>
        /// union of any number of meshes in one arrangement; null if Compute() fails, which with the defaults includes an open mesh
        /// (AllowOpenMeshes is false; use the constructor to set it)
        /// </summary>
        public static DMesh3 Union(IEnumerable<DMesh3> meshes)
        {
            var op = new ExactMeshBoolean(meshes, Operations.Union);
            return op.Compute() ? op.Result : null;
        }

        /// <summary>
        /// intersection of any number of meshes in one arrangement; null if Compute() fails, which with the defaults includes an open
        /// mesh (AllowOpenMeshes is false; use the constructor to set it)
        /// </summary>
        public static DMesh3 Intersection(IEnumerable<DMesh3> meshes)
        {
            var op = new ExactMeshBoolean(meshes, Operations.Intersection);
            return op.Compute() ? op.Result : null;
        }


        ExactMeshArrangement arr;

        /// <summary>
        /// #1630, stage 2 of docs/internal/design/COPLANAR_REGION_CLIPPING.md (internal, off by default): region clipping. A flat edge of a region (a set of triangles
        /// of one mesh in one exact plane joined through edges that traverse in opposite directions) does not cut the coplanar triangles of the other
        /// meshes. A piece is output from the stack's first triangle as before: the members of a stack are triangles of other meshes, so the region of the lowest rank is that of the lowest mesh.
        /// The result is the same surface; the triangulation of coplanar clusters differs. The stack walk is not used with it.
        /// </summary>
        internal bool RegionClipping = true;
        // per vertex of the first mesh: made by the caller inside a flat face (ExactMeshPlaneNet), so SimplifyFlatRegions may remove it like a point of its own. null: none
        internal bool[] AddedVertices;
        // per triangle id of the first mesh, how often it counts in the winding numbers (at least 1): the same solid as that many copies of the triangle, but cut
        // only once. null: every triangle once. The first mesh must be closed with these numbers. Only for the plain operations on solids: not with sheets,
        // open first meshes, orientation by nesting or RetainClassification
        internal int[] TriangleWeights;

        // the arrangement of Compute() with this instance's settings (also the one-mesh arrangement of nest_input)
        /// <summary>
        /// internal: per input mesh (null: none; set by SolidBooleanPipeline from SelfIntersectionCertificate before Compute) whether the
        /// mesh is certified to have no self-intersections, so that the arrangement does not look for the pairs of its triangles with
        /// each other (#2273). Only an input that reaches the arrangement as the given object is skipped (not a prepared copy)
        /// </summary>
        internal bool[] CertifiedInputs;

        // the mesh the caller gave as input i (Meshes, or MeshA and MeshB)
        DMesh3 given_input(int i)
        {
            if (Meshes != null)
                return i < Meshes.Count ? Meshes[i] : null;
            return i == 0 ? MeshA : (i == 1 ? MeshB : null);
        }

        bool[] skip_self_pairs_of(List<DMesh3> inputs)
        {
            if (CertifiedInputs == null)
                return null;
            bool[] skip = null;
            for (int i = 0; i < inputs.Count && i < CertifiedInputs.Length; ++i)
                if (CertifiedInputs[i] && (object)inputs[i] == (object)given_input(i)) {
                    if (skip == null)
                        skip = new bool[inputs.Count];
                    skip[i] = true;
                }
            return skip;
        }

        /// <summary>
        /// ExactMeshArrangement.CoverMesh (docs/internal/design/MITERED_COVERED_CUT_LINES.md): closed polyhedra strictly inside which no point is on the result's boundary; the caller
        /// guarantees it (each is part of the operands, and no operand has a negative winding number there). Null (default), or an input that is not closed: the arrangement is complete.
        /// </summary>
        internal DMesh3 CoverMesh;
        /// <summary>
        /// ExactMeshArrangement.CoverCore, used with CoverMesh only: a part of space in which no point of the result's boundary is expected. If the result, before its rounding, is not closed,
        /// or empty, that was wrong, and Compute starts again without (CoreFellBack)
        /// </summary>
        internal Func<int, Func<Vector3d, Vector3d, int>> CoverCore;
        /// <summary> with CoverCore: whether the result, closed and before its rounding, is right although the core was left out. If not, Compute starts again without too </summary>
        internal Func<DMesh3, bool> CoreAgrees;
        /// <summary> of the last Compute: ExactMeshArrangement.UsedCore and CoreCulled, of the run whose result it returned, and whether a run before it was given up </summary>
        internal bool UsedCore, CoreFellBack;
        internal int CoreCulled;
        /// <summary> (tests) ExactMeshArrangement.CoverFacets and CoverCellDepth: without the outer planes of the covers, without the open cells </summary>
        internal bool CoverFacets = true;
        internal int CoverCellDepth = ExactMeshArrangement.DefaultCoverCellDepth;
        /// <summary> ExactMeshArrangement.CoverMinCrossings, CoverMaxCrossings </summary>
        internal double CoverMinCrossings, CoverMaxCrossings = double.MaxValue;
        /// <summary> of the last Compute with a CoverMesh: ExactMeshArrangement.CoverCrossings, CoverDeepCrossings, and whether the covers were used or all lines cut </summary>
        internal double CoverCrossings, CoverDeepCrossings;
        internal bool UsedCovers;
        /// <summary>
        /// ExactMeshArrangement.OnlyAskCovers: where the covers do not pay, Compute is the one with all lines; where they do, it returns false with UsedCovers and the status NotComputed,
        /// before anything is cut, and the caller takes another way (MeshMiteredOffset, the shell of a closed solid)
        /// </summary>
        internal bool OnlyAskCovers;
        /// <summary> ExactMeshArrangement.CoversMayBeNegative </summary>
        internal bool CoversMayBeNegative;

        // the same boolean as with CoverMesh null, bit for bit
        bool compute_with_all_lines()
        {
            DMesh3 covers = CoverMesh;
            double crossings = CoverCrossings, deepCrossings = CoverDeepCrossings;
            CoverMesh = null;
            try {
                return Compute();
            } finally {
                CoverMesh = covers;
                CoverCrossings = crossings;
                CoverDeepCrossings = deepCrossings;
            }
        }

        // the same boolean as with CoverCore null, bit for bit
        bool compute_without_core()
        {
            Func<int, Func<Vector3d, Vector3d, int>> core = CoverCore;
            CoverCore = null;
            try {
                return Compute();
            } finally {
                CoverCore = core;
                CoreFellBack = true;
            }
        }

        // the same boolean as with CullOutsideA, bit for bit (#3507)
        bool compute_without_cull()
        {
            CullOutsideA = false;
            try {
                bool ok = Compute();
                CullDropped = true;
                return ok;
            } finally {
                CullOutsideA = true;
            }
        }

        ExactMeshArrangement new_arrangement(List<DMesh3> inputs)
        {
            return new ExactMeshArrangement(inputs) {
                CoverMesh = CoverMesh, CoverCore = CoverMesh != null && SkipMeshOutput == false ? CoverCore : null, CoversMayBeNegative = CoversMayBeNegative, OnlyAskCovers = OnlyAskCovers, CoverFacets = CoverFacets, CoverCellDepth = CoverCellDepth, CoverMinCrossings = CoverMinCrossings, CoverMaxCrossings = CoverMaxCrossings,
                SkipSelfPairs = skip_self_pairs_of(inputs), SelfIntersections = true, DisableFilters = DisableFilters, CandidateBatchSize = CandidateBatchSize,
                FixedWidthPoints = FixedWidthPoints, MaxPieces = MaxPieces, Cancellation = Cancellation, LocalFilters = LocalTriangulationFilters,
                HashSalt = ArrangementHashSalt, SingleShard = ArrangementSingleShard, PreDecideCoplanar = ArrangementPreDecideCoplanar,
                LinearCoplanarPairs = ArrangementLinearCoplanarPairs && CoverMesh == null, LinearProxyCostRatio = ArrangementLinearProxyCostRatio,
                ParallelProxySelfJoin = ArrangementParallelProxySelfJoin,
                RecordEdgeLines = CoplanarWalk && CoverMesh == null, EdgeLinesMinCoplanar = CoplanarWalkMinCoplanar, RegionClipping = RegionClipping,
                PreserveTriangleGroups = PreserveTriangleGroups, TriangleWeights = TriangleWeights };
        }

        // the other edit orders of the last run (RoundingLastOrders), side by side (#3697): each repairs its own copy of the exact result, and the first clean one in the order of
        // their numbers is taken. None clean: Rounding and Result stay
        void last_orders(DMesh3 beforeRepair, int orders)
        {
            MeshRoundingRepair failed = Rounding;
            Func<int, MeshRoundingRepair> make = (k) => {
                MeshRoundingRepair r = retry_repair(new DMesh3(beforeRepair, false, MeshComponents.VertexNormals), failed, k + 1, failed.ConflictSearch);
                r.JointSampleLong = true;
                if (RetryMaxPassesForTests >= 0)
                    r.MaxPasses = RetryMaxPassesForTests;
                if ((LastOrdersWithoutPassForTests >> (k + 1) & 1) != 0)
                    r.MaxPasses = 0;
                if (RetryMaxDisplacementForTests >= 0)
                    r.MaxDisplacement = RetryMaxDisplacementForTests;
                return r;
            };
            int index;
            MeshRoundingRepair clean = MeshRoundingRepair.FirstClean(orders, make, Cancellation, out index);
            for (int k = 1; k <= Math.Min(orders, index + 1); ++k) {
                ++RetryRunsForTests;
                RetryOrdersForTests.Add(k);
            }
            if (clean == null)
                return;
            Rounding = clean;
            Result = clean.Mesh;
            Counts["rounding_retries"] = index + 1;
        }

        // whether two vertices are at one exact point (their ids per vertex, or -1): the exact result touches itself there
        static bool repeats_a_point(int[] ids)
        {
            int most = -1;
            foreach (int id in ids)
                most = Math.Max(most, id);
            var seen = new bool[most + 1];
            foreach (int id in ids) {
                if (id < 0)
                    continue;
                if (seen[id])
                    return true;
                seen[id] = true;
            }
            return false;
        }

        // sheets crossed in an edge where the solid touches itself (#3379), or a degenerate triangle beside one, and no other crossing or contact, are what the repair left
        static bool crossed_only(MeshRoundingRepair r)
        {
            return (r.crossed_left() > 0 || (r.InitialCrossedContacts > 0 && r.RemainingDegenerate > 0)) && r.RemainingIntersections == 0 && r.RemainingFalseContacts == 0 && r.EvaluationLimitReached == false && r.OutsideRange == false;
        }

        // ---- RoundingLeftoverCure where another step could have answered the result first (#4491): only there the repair begins again ----
        static int defects_left(MeshRoundingRepair r)
        {
            return r.RemainingIntersections + r.RemainingDegenerate + r.RemainingFalseContacts + r.crossed_left();
        }

        // The exact result repaired again, now with the points at open edges free. Taken if it is clean, or if it has fewer defects and no kind of them more. Else Rounding and
        // Result stay
        void leftover_cure(DMesh3 beforeRepair)
        {
            MeshRoundingRepair failed = Rounding, r = retry_repair(new DMesh3(beforeRepair, false, MeshComponents.VertexNormals), failed, 0, true);
            r.MovePointsAtOpenEdges = true;
            r.OpenEdgeMaxPairTests = RoundingLeftoverCureMaxPairTests;
            r.CureCrossedContacts = RoundingConflictSearch != false;
            r.Apply();
            // (also where it is not taken: Rounding, which stays then, knows nothing of this work)
            Counts["rounding_leftover_pair_tests"] = r.OpenEdgePairTests;
            if (leftover_cure_is_better(r, failed) == false)
                return;
            Rounding = r;
            Result = r.Mesh;
            Counts["rounding_leftover_cure"] = 1;
        }

        // the repair with the cure left defects of another kind: the one without it, which stays if the cure is not better
        void without_leftover_cure(DMesh3 beforeRepair)
        {
            MeshRoundingRepair cured = Rounding, r = retry_repair(new DMesh3(beforeRepair, false, MeshComponents.VertexNormals), cured, 0, cured.ConflictSearch);
            r.CureCrossedContacts = cured.CureCrossedContacts;
            r.CureCrossedBesideDegenerate = cured.CureCrossedBesideDegenerate;
            r.JointSampleDegenerateOnly = cured.JointSampleDegenerateOnly;
            r.JointSampleLong = cured.JointSampleLong;
            r.Apply();
            if (leftover_cure_is_better(cured, r))
                return;
            Rounding = r;
            Result = r.Mesh;
        }

        internal static bool leftover_cure_is_better(MeshRoundingRepair r, MeshRoundingRepair failed)
        {
            bool noneMore = r.RemainingIntersections <= failed.RemainingIntersections && r.RemainingDegenerate <= failed.RemainingDegenerate
                && r.RemainingFalseContacts <= failed.RemainingFalseContacts && r.crossed_left() <= failed.crossed_left()
                && r.RemovedResolvable <= failed.RemovedResolvable && r.ScaleDisparity <= failed.ScaleDisparity;
            return r.IsClean || (noneMore && defects_left(r) < defects_left(failed));
        }

        // Such a result: the exact result repaired again. First with no edit that crosses the sheets (RefuseCrossingEdits: an edit can have laid them so that no move uncrosses
        // them), in the four edit orders side by side; then once as the first time, with the longer search (CrossedContactWalk). The first clean one in this order is taken.
        // None clean: Rounding and Result stay
        void crossed_orders(DMesh3 beforeRepair)
        {
            const int Orders = 4;
            MeshRoundingRepair failed = Rounding;
            MeshRoundingRepair make(int order, bool walk)
            {
                MeshRoundingRepair r = retry_repair(new DMesh3(beforeRepair, false, MeshComponents.VertexNormals), failed, order, failed.ConflictSearch);
                r.CureCrossedContacts = r.CureCrossedBesideDegenerate = true;
                r.RefuseCrossingEdits = walk == false;
                r.CrossedContactWalk = walk;
                return r;
            }
            int index;
            MeshRoundingRepair clean = MeshRoundingRepair.FirstClean(Orders, (k) => make(k, false), Cancellation, out index);
            if (clean == null)
                clean = MeshRoundingRepair.FirstClean(1, (k) => make(0, true), Cancellation, out _);
            RetryRunsForTests += clean == null || index == Orders ? Orders + 1 : index + 1;
            if (clean == null)
                return;
            Rounding = clean;
            Result = clean.Mesh;
            Counts["rounding_crossed_retries"] = index + 1;
        }

        // #2641: a repair of the exact result before rounding with the settings of an earlier one and another edit order
        // a refusal the retry may try again: only 1 to 5 degenerate triangles are left, nothing intersects, no false contact, the effort limit was not hit
        internal static bool retry_eligible(MeshRoundingRepair r, int mostDegenerate = RetryMostDegenerate)
        {
            return r.IsClean == false && r.RemainingIntersections == 0 && r.RemainingFalseContacts == 0
                && r.RemainingDegenerate >= 1 && r.RemainingDegenerate <= mostDegenerate && r.EvaluationLimitReached == false
                && r.ScaleDisparity == 0 && r.ScaleNotFinite == false && r.OutsideRange == false;
        }

        internal static MeshRoundingRepair retry_repair(DMesh3 mesh, MeshRoundingRepair like, int variant, bool conflictSearch)
        {
            return new MeshRoundingRepair(mesh) {
                SharedPositionsTouch = like.SharedPositionsTouch, FixedVertexF = like.FixedVertexF, FixedWhereCoarse = like.FixedWhereCoarse,
                PointIdF = like.PointIdF, ExactVertexF = like.ExactVertexF,
                UlpFactor = like.UlpFactor, AbsoluteTolerance = like.AbsoluteTolerance,
                MaxDisplacement = like.MaxDisplacement, DegenerateArea = like.DegenerateArea, DegenerateAreaDiagonal = like.DegenerateAreaDiagonal, MaxPairTests = like.MaxPairTests,
                PairTestsDefectScale = like.PairTestsDefectScale, PairTestsMaxGrowth = like.PairTestsMaxGrowth,
                KeepWhenEmptied = like.KeepWhenEmptied, RemoveMisplacedParts = like.RemoveMisplacedParts, ConflictSearch = conflictSearch, OrderVariant = variant
            };
        }

        /// <summary>
        /// Compute the boolean into Result. Returns false (and sets Error and Status) if there is no input, an
        /// input is null, has non-finite coordinates, or is open while AllowOpenMeshes is false, if SkipMeshOutput is
        /// true without RetainClassification (Status InvalidInput), if the result is not
        /// clean with StrictRounding (Status RoundingNotClean), if the arrangement would have more than MaxPieces pieces
        /// (Status BudgetExceeded), or if Cancellation was cancelled (Status Cancelled); otherwise true
        /// (Status Success). An empty result (for example the intersection of disjoint meshes) is a success with
        /// an empty Result mesh. When SkipMeshOutput is true (with RetainClassification = true), Compute() stops after
        /// classification with Status Success and Result null.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        public bool Compute()
        {
            Result = null;
            Error = null;
            Status = BooleanStatus.NotComputed;
            RetryRunsForTests = 0;
            RetryOrdersForTests.Clear();
            Rounding = null;
            roundingAcceptedThin = false;
            AcceptedInputDegenerates = 0;
            AcceptedRemovedVolume = 0;
            ResultExactVertices = null;
            ResultProvenance = null;
            Sources = null;
            RoundingProvenance = null;
            RoundingSources = null;
            currentPrepared = null;
            exactResult = null;
            // (the meshes or the operation may have changed since the last call)
            IntersectingPairs = SelfIntersectingPairs = NonManifoldEdges = NonManifoldTriangles = DroppedTriangles = SplitNonManifoldEdges = ConflictEdges = Patches = RemovedVertices = 0;
            SimplifyParallelComponents = 0;
            SimplifyKernelFallbacks = SimplifyRemoveDegreeSum = SimplifyDelaunayScans = 0;
            ArrangementPreDecidedPairs = ArrangementUsedPrecomputedSelfPairs = 0;
            UsedCellGraph = UsedCovers = false;
            CullDropped = dropCull = false;
            CoverCrossings = CoverDeepCrossings = 0;
            CoreCulled = 0;
            UsedCore = CoreFellBack = false;
            CellGraphPatches = CellGraphCells = CellGraphAnchorRays = CellGraphChainReused = CellGraphFastCase1 = CellGraphFastCase2 = CellGraphRadialFallbacks = 0;
            fullVertexCopies = null;
            SplitBowtieVertices = 0;
            ReorientedTriangles = Contacts = InsideOutCells = InsideOutUndecided = 0;
            InsideOutCellsOfInput = null;
            WindingOutsideZeroOneOfInput = null;
            NestingSelfIntersectingPairsOfInput = null;
            ExactWindingA = ExactWindingB = false;
            ExactWinding = null;
            openWithoutEffect = new List<int>();
            SheetReason = SheetRefusal.None;
            SheetError = null;
            SheetWitnessMesh = SheetWitnessTriangle = SheetWitnessTriangle2 = -1;
            SheetWitnessPoint = Vector3d.Zero;
            SheetConflictingCells = SheetUncutCells = 0;
            sheetRole = null;
            PhaseMilliseconds = new Dictionary<string, long>(PhaseNamesForTests);
            PhaseAllocatedBytes = new Dictionary<string, long>();
            Counts = new Dictionary<string, long>();
            var inputClock = new PhaseClock(PhaseMilliseconds, PhaseAllocatedBytes);
            // (the whole run, for the phase "cull_dropped" where it is thrown away)
            Dictionary<string, long> runMilliseconds = new Dictionary<string, long>(), runBytes = new Dictionary<string, long>();
            var runClock = new PhaseClock(runMilliseconds, runBytes);
            arr = null;
            bounds.Clear();
            windingTrees.Clear();
            antipodalWindingTrees.Clear();
            antipodalSegments.Clear();
            antipodalFar.Clear();
            segmentProjections.Clear();
            segmentL1.Clear();
            OpenWindingPerPiece = null;
            StacksPerPiece = null;
            CertificateFront = null;
            CertificateKeep = CertificateFlip = null;
            CertificateAssembled = null;
            antipodalUndecided = 0;
            antipodalWide = 0;
            antipodalUnresolved = 0;
            antipodalFastWinding = 0;
            antipodalSnapped = 0;
            hierUsed = hierFallbacks = 0;
            perPatchDecided = perPatchSaved = 0;
            PerPatchMismatches = 0;
            tracedCount = tracedDirect = tracedCarried = tracedExactCentroids = tracedCrossSteps = tracedCrossFallbacks = tracedCrossCandidates = tracedClusters = 0;
            TracedStatus1RaySkipped = 0;
            footprintDropped = footprintPassed = 0;
            TracedSurfaceCarried = TracedSurfaceReplayed = 0;
            TracedSurfaceCarriedPerMesh = null;
            safeSurfaceEdges = null;
            AntipodalEarlyExits = 0;
            OpenRegionCulled = 0;
            OpenRegionCullEvaluations = 0;
            if (r1FallbackNoCull == false)
                R1FallbackTriggered = false;
            antipodalPrepared = false;
            r1CulledBy = null;
            PatchWindingEvaluated = 0;
            coplanarTests = tracedExactSides = 0;
            planeLimbs = null;
            TracedMismatches = 0;
            TracedMismatchMargins = null;
            antipodalExact.Clear();
            OpenBoundarySegments = null;
            DoubledInputs = null;
            List<DMesh3> inputs = Meshes ?? new List<DMesh3>() { MeshA, MeshB };
            if (inputs.Count == 0)
                return fail(BooleanStatus.InvalidInput, "no input meshes");
            foreach (DMesh3 m in inputs)
                if (m == null)
                    return fail(BooleanStatus.InvalidInput, "input mesh is null");
            if (SkipMeshOutput && RetainClassification == false)
                return fail(BooleanStatus.InvalidInput, "SkipMeshOutput requires RetainClassification = true");
            // the roles (a sheet is used as given: it is not reoriented or repaired, and its winding is a cell label)
            bool[] sheet = null;
            if (Roles != null) {
                if (Roles.Count > inputs.Count)
                    return fail(BooleanStatus.InvalidInput, "more roles than input meshes");
                for (int m = 0; m < Roles.Count; ++m) {
                    if (Roles[m] != InputRole.Solid && Roles[m] != InputRole.Sheet)
                        return fail(BooleanStatus.InvalidInput, "an input role is not a defined value");
                    if (Roles[m] == InputRole.Sheet) {
                        if (sheet == null)
                            sheet = new bool[inputs.Count];
                        sheet[m] = true;
                    }
                }
            }
            sheetRole = sheet;
            if (sheet != null) {
                if (WindingPredicate is not null)
                    return refuse_sheet(SheetRefusal.WithWindingPredicate, "a sheet cannot be used with a WindingPredicate");
                if (Operation == Operations.Union)
                    return refuse_sheet(SheetRefusal.InUnion, "a sheet cannot be used in a Union");
                if (Operation == Operations.Intersection)
                    return refuse_sheet(SheetRefusal.InIntersection, "a sheet cannot be used in an Intersection");
                if (sheet[0])
                    return refuse_sheet(SheetRefusal.AsFirstOperand, "a sheet cannot be the first operand of a Difference");
            }
            if (TriangleWeights != null) {
                if (sheet != null || Orientation == OrientationModes.ByNesting || RetainClassification || ForceGeneralizedWinding)
                    return fail(BooleanStatus.InvalidInput, "TriangleWeights is for closed solids: not with sheets, orientation by nesting, RetainClassification or ForceGeneralizedWinding");
                if (TriangleWeights.Length < inputs[0].MaxTriangleID)
                    return fail(BooleanStatus.InvalidInput, "TriangleWeights has fewer entries than the first mesh has triangle ids");
                for (int t = 0; t < inputs[0].MaxTriangleID; ++t)
                    if (inputs[0].IsTriangle(t) && TriangleWeights[t] < 1)
                        return fail(BooleanStatus.InvalidInput, "a triangle weight is below 1");
            }
            if (ReadOneSide && TriangleWeights == null)
                inputs = read_one_side(inputs, sheet);
            // inconsistently oriented inputs (flipped triangles, as from broken files) are oriented consistently per
            // component first, on copies: their winding numbers are not meaningful otherwise (the generalized
            // winding number jumps the wrong way across a flipped triangle, so next to it the inside reads as outside)
            // (prepare_input; the first mesh's from PreparedFirst when it was prepared once for several booleans)
            PreparedInput[] prepared = prepare_inputs(inputs, sheet);
            for (int m = 0; m < inputs.Count; ++m)
                if (prepared[m].Finite == false)
                    return fail(BooleanStatus.InvalidInput, "input meshes have non-finite coordinates");
            for (int m = 0; m < inputs.Count; ++m)
                if (prepared[m].Refusal != SheetRefusal.None) {
                    SheetWitnessMesh = m;
                    SheetWitnessTriangle = prepared[m].RefusalTriangle;
                    return refuse_sheet(prepared[m].Refusal, "input " + input_number(m) + " (a sheet): " + prepared[m].RefusalText);
                }
            if (Orientation == OrientationModes.ByNesting) {
                // (each input on its own: its nesting is that of its own triangles; the ray is exact, see nest_input)
                NestingSelfIntersectingPairsOfInput = new int[inputs.Count];
                for (int m = 0; m < inputs.Count; ++m) {
                    if (sheet != null && sheet[m])
                        continue;       // (a sheet is used as given: it is never oriented)
                    string nestError;
                    BooleanStatus nestStatus = nest_input(inputs[m], m, ref prepared[m], out nestError);
                    if (nestStatus == BooleanStatus.Cancelled)
                        return cancelled();
                    if (nestStatus != BooleanStatus.Success)
                        return fail(nestStatus, nestError);
                }
            }
            inputs = new List<DMesh3>(inputs);
            ExactWinding = new bool[inputs.Count];
            for (int m = 0; m < inputs.Count; ++m) {
                inputs[m] = prepared[m].Input;
                ReorientedTriangles += prepared[m].Reoriented;
                ExactWinding[m] = prepared[m].Closed && ForceGeneralizedWinding == false;
            }
            // a component that is closed by itself only after flipping some of its triangles: its own orientation does not say
            // which side is inside (decided per component: other, open components of the mesh do not switch this off)
            for (int m = 0; m < inputs.Count; ++m)
                if (Orientation == OrientationModes.Refuse && prepared[m].ReorientedInClosed > 0)
                    return fail(BooleanStatus.InconsistentOrientation, "input mesh " + input_number(m) + " is inconsistently oriented: " + prepared[m].ReorientedInClosed + " of its " +
                        prepared[m].Source.TriangleCount + " triangles disagree with the orientation of the larger part of a closed component (Orientation = AreaMajority reorients by area)");
            if (TriangleWeights != null && ExactWinding[0] == false)
                return fail(BooleanStatus.OpenInput, "the first mesh is not closed when its triangles count as often as TriangleWeights says");
            ExactWindingA = ExactWinding[0];
            ExactWindingB = inputs.Count > 1 && ExactWinding[1];
            if (sheet != null && ExactWinding[0] == false)
                return refuse_sheet(SheetRefusal.WorkpieceNotClosed, "the first mesh (the workpiece of a sheet) must be closed (every edge used equally often in both directions)");
            if (AllowOpenMeshes == false && any_generalized())
                return fail(BooleanStatus.OpenInput, open_input_error());
            // (the paths of open inputs, eg CrossingGrid and TouchesMesh, take the recorded lines as every contact of two meshes)
            for (int m = 0; m < inputs.Count; ++m)
                if (CoverMesh != null && ExactWinding[m] == false)
                    return compute_with_all_lines();

            inputClock.Lap("input");
            if (Cancellation.IsCancellationRequested)
                return cancelled();
            arr = new_arrangement(inputs);
            arr.ReleaseTouchAfterTriangulation = !any_generalized() && !KeepArrangementTouch;
            if (PrecomputedSelfPairs != null) {
                IReadOnlyList<Index2i>[] forwarded = null;
                for (int m = 0; m < inputs.Count && m < PrecomputedSelfPairs.Length; ++m) {
                    if (PrecomputedSelfPairs[m] != null && inputs[m] == prepared[m].Source) {
                        if (forwarded == null)
                            forwarded = new IReadOnlyList<Index2i>[inputs.Count];
                        forwarded[m] = PrecomputedSelfPairs[m];
                    }
                }
                arr.PrecomputedSelfPairs = forwarded;
            }
            arr.EnableEarlyPieceBudgetCheck = EnableEarlyPieceBudgetCheck;
            if (should_cull_open_regions(inputs, sheet)) {
                arr.TrackCrossMeshTouch = true;
                arr.PostIntersectionCuller = this;
            }
            // (the built-in Difference and Intersection only: a WindingPredicate may keep points outside the first mesh;
            // the first mesh closed, so that the exact ray decides inside and outside)
            // (Difference: inside the first mesh; Intersection: inside every mesh, so against each closed one, in mesh order)
            if (CullOutsideA && WindingPredicate is null && (Operation == Operations.Difference || Operation == Operations.Intersection)
                && inputs.Count > 1) {
                var against = new List<int>();
                for (int m = 0; m < inputs.Count && (m == 0 || Operation == Operations.Intersection); ++m)
                    if (ExactWinding[m])
                        against.Add(m);
                if (against.Count > 0) {
                    arr.CullOutsideOf = against.ToArray();
                    arr.CullPrepare = () => { foreach (int m in against) { BigInteger[] min, max; mesh_bounds(m, out min, out max); } };
                    arr.CullTest = cull_outside;
                }
            }
            arr.Compute();
            if (CoverMesh != null) {
                CoverCrossings = arr.CoverCrossings;
                CoverDeepCrossings = arr.CoverDeepCrossings;
                CoreCulled = arr.CoreCulled;
                UsedCore = arr.UsedCore;
            }
            if (arr.CoversDoNotPay) {
                return compute_with_all_lines();        // (nothing is cut yet)
            }
            UsedCovers = CoverMesh != null;
            if (OnlyAskCovers && UsedCovers) {
                Status = BooleanStatus.NotComputed;
                Error = "the covered cut lines are to be left out";
                return false;
            }
            ArrangementPreDecidedPairs = arr.PreDecidedPairs;
            ArrangementUsedPrecomputedSelfPairs = arr.UsedPrecomputedSelfPairs;
            IntersectingPairs = arr.IntersectingPairs - arr.SelfIntersectingPairs;
            SelfIntersectingPairs = arr.SelfIntersectingPairs;
            foreach (var kv in arr.PhaseMilliseconds)
                PhaseMilliseconds[kv.Key] = kv.Value;
            foreach (var kv in arr.PhaseAllocatedBytes)
                PhaseAllocatedBytes[kv.Key] = kv.Value;
            Counts["candidate_pairs"] = arr.CandidatePairs;
            Counts["self_join_skipped"] = arr.SkippedSelfJoins;
            // (the pair path choice of the Stage 5 proxy path, #2293: 0 where the proxy path was not asked for)
            Counts["path_choice_candidate_planes"] = arr.PathChoiceCandidatePlanes;
            Counts["path_choice_selected_planes"] = arr.PathChoiceSelectedPlanes;
            Counts["path_choice_selected_triangles"] = arr.PathChoiceSelectedTriangles;
            Counts["path_choice_early_exit"] = arr.PathChoiceEarlyExit ? 1 : 0;
            Counts["path_choice_fallback"] = arr.PathChoiceFallback ? 1 : 0;
            Counts["path_choice_fallback_hub"] = arr.PathChoiceFallbackHub ? 1 : 0;
            Counts["used_linear_coplanar_pairs"] = arr.UsedLinearCoplanarPairs ? 1 : 0;
            Counts["t3a_culled"] = arr.CulledCount;
            Counts["t3a_cull_tests"] = arr.CullTests;
            Counts["r1_open_culled"] = arr.PostCulledCount;
            Counts["r1_open_evals"] = OpenRegionCullEvaluations;
            Counts["intersecting_pairs"] = arr.IntersectingPairs;
            Counts["points"] = arr.PointCount;
            Counts["merged_points"] = arr.MergedPoints;
            if (!EnableEarlyPieceBudgetCheck || MaxPieces <= 0 || arr.HasPiecePrediction)
                Counts["predicted_pieces"] = arr.PredictedPieces;
            if (arr.Stopped == ExactMeshArrangement.StopReason.Cancelled)
                return cancelled();
            if (arr.PieceLowerBound > 0) {
                Counts["piece_lower_bound"] = arr.PieceLowerBound;
                return fail(BooleanStatus.BudgetExceeded, string.Format(System.Globalization.CultureInfo.InvariantCulture,
                    "the arrangement has at least {0} pieces, more than MaxPieces = {1}", arr.PieceLowerBound, MaxPieces));
            }
            if (arr.Stopped == ExactMeshArrangement.StopReason.Budget)
                return fail(BooleanStatus.BudgetExceeded, string.Format(System.Globalization.CultureInfo.InvariantCulture,
                    "the arrangement would have {0} pieces, more than MaxPieces = {1}", arr.PredictedPieces, MaxPieces));
            Counts["pieces"] = arr.Output.Count;
            // (L3: the triangulation's local filter, points converted and exact stages decided)
            Counts["l3_local_points"] = arr.LocalFilterPoints;
            Counts["l3_local_decided"] = arr.LocalFilterDecided;
            Counts["l3_construction_zeros"] = arr.ConstructionZeros;

            if (!RetainClassification && !KeepArrangementTouch && !RecordCertificate && arr.FixedPointCount >= 16384)
                arr.EvictNonRationalFixedPoints();

            var clock = new PhaseClock(PhaseMilliseconds, PhaseAllocatedBytes);
            bool[] keep, flip;
            windingSides = windingExactSides = 0;
            classify(out keep, out flip);
            if (dropCull) {
                runClock.Lap("cull_dropped");
                bool ran = compute_without_cull();
                PhaseMilliseconds["cull_dropped"] = runMilliseconds["cull_dropped"];
                PhaseAllocatedBytes["cull_dropped"] = runBytes["cull_dropped"];
                return ran;
            }
            if (SheetReason != SheetRefusal.None) {
                Result = null;
                return fail(BooleanStatus.SheetRefused, SheetError);
            }
            // (#2409 R1) OpenInputsWithoutEffect exactness fallback: if R1 culled an input region of X via w_Y > 0.5
            // (so keep == false without seeing Y's effect on X), and Y had no other piece where its winding changed a
            // kept/dropped decision, re-run without R1 so OpenInputsWithoutEffect matches master identically.
            if (Cancellation.IsCancellationRequested == false && arr.PostCulledCount > 0 && r1CulledBy != null
                && classifiedWithoutEffect != null && classifiedWithoutEffect.Count > 0 && r1FallbackNoCull == false) {
                bool conflict = false;
                foreach (int m in classifiedWithoutEffect)
                    if (m >= 0 && m < r1CulledBy.Length && r1CulledBy[m])
                        conflict = true;
                if (conflict) {
                    R1FallbackTriggered = true;
                    r1FallbackNoCull = true;
                    try {
                        return Compute();
                    } finally {
                        r1FallbackNoCull = false;
                    }
                }
            }
            // (#1587: before the certificate takes the classification, so a failed run keeps none)
            if (Cancellation.IsCancellationRequested == false) {
                Counts["antipodal_undecided"] = antipodalUndecided;
                Counts["antipodal_wide"] = antipodalWide;
                Counts["antipodal_unresolved"] = antipodalUnresolved;
                Counts["antipodal_fast_winding"] = antipodalFastWinding;
                if (antipodalUnresolved > antipodalFastWinding) {
                    // (only with UnresolvedByFastWinding false: a piece whose generalized winding number nothing decided is
                    // not read as outside, silently)
                    Result = null;
                    arr.Trees = null;
                    return fail(BooleanStatus.OpenInput, unresolved_error());
                }
            }
            // (before the certificate takes the classification, so a refused run keeps none)
            string insideOutError = Cancellation.IsCancellationRequested ? null : inside_out_refusal(prepared);
            insideOutEffect = null;
            if (insideOutError is null == false) {
                if (CountInsideOutCells)
                    InsideOutCells = count_inside_out(prepared);
                StacksPerPiece = null;
                Result = null;
                arr.Trees = null;
                return fail(BooleanStatus.InsideOutInput, insideOutError);
            }
            if (RecordCertificate || RetainClassification) {
                CertificateKeep = (bool[])keep.Clone();
                CertificateFlip = (bool[])flip.Clone();
            }
            clock.Lap("classification");
            if (Cancellation.IsCancellationRequested)
                return cancelled();
            if (CountInsideOutCells)
                InsideOutCells = count_inside_out(prepared);
            if (Cancellation.IsCancellationRequested)
                return cancelled();
            // (the box trees are read by the winding queries of the classification only: about 80 bytes per input
            // triangle that the simplification, assembly and rounding would otherwise carry)
            arr.Trees = null;
            Counts["winding_plane_sides"] = windingSides;
            Counts["winding_plane_sides_exact"] = windingExactSides;
            Counts["antipodal_meshes"] = antipodalSegments.Count;
            Counts["l1_patch_decided"] = perPatchDecided;
            Counts["l1_evaluations_saved"] = perPatchSaved;
            Counts["l2_traced"] = tracedCount;
            Counts["l2_direct"] = tracedDirect;
            Counts["l2_carried"] = tracedCarried;
            // (T5: the steps between pieces of different input triangles, those that fell back to the piece's own ray, the
            // box-tree candidates of those steps, and the clusters)
            Counts["l2_cross_steps"] = tracedCrossSteps;
            Counts["l2_cross_fallbacks"] = tracedCrossFallbacks;
            Counts["l2_cross_candidates"] = tracedCrossCandidates;
            Counts["l2_clusters"] = tracedClusters;
            // (L2: the pieces whose exact centroid was computed, where a filter failed or for the piece's own ray)
            Counts["l2_exact_centroids"] = tracedExactCentroids;
            // (#1047: the sides L2's steps took past the filter, computed where the memo did not have them, the trivial
            // zeros of a piece's own or a coplanar triangle included; the exact containment tests of the coplanar stacks)
            Counts["l2_exact_sides"] = tracedExactSides;
            Counts["coplanar_tests"] = coplanarTests;
            planeLimbs = null;       // (#1047: the planes' limbs are not needed after the classification)
            Counts["antipodal_snapped"] = antipodalSnapped;
            // (lever 1: the evaluations decided by the hierarchical sum, and those it handed to the full sum)
            Counts["antipodal_hierarchical"] = hierUsed;
            Counts["antipodal_hierarchical_fallbacks"] = hierFallbacks;
            if (UsedCellGraph) {
                Counts["cell_graph_patches"] = CellGraphPatches;
                Counts["cell_graph_cells"] = CellGraphCells;
                Counts["cell_graph_anchors"] = CellGraphAnchorRays;
                Counts["cell_graph_chain_reused"] = CellGraphChainReused;
                Counts["cell_graph_fast1"] = CellGraphFastCase1;
                Counts["cell_graph_fast2"] = CellGraphFastCase2;
                Counts["cell_graph_radial_fallbacks"] = CellGraphRadialFallbacks;
            }
            if (SkipMeshOutput) {
                openWithoutEffect = classifiedWithoutEffect;
                Status = BooleanStatus.Success;
                return true;
            }
            currentPrepared = prepared;
            Result = assemble(keep, flip);
            // (an empty result has nothing open, but only CoreAgrees can tell it from a core that took everything)
            if (UsedCore && ((Result.TriangleCount > 0 || CoreAgrees is null) && Result.IsClosed() == false || CoreAgrees is not null && CoreAgrees(Result) == false) && Cancellation.IsCancellationRequested == false)
                return compute_without_core();
            if (RecordCertificate)
                CertificateAssembled = new DMesh3(Result, false, MeshComponents.None);
            clock.Lap("assembly");
            if (Cancellation.IsCancellationRequested)
                return cancelled();
            Counts["removed_vertices"] = RemovedVertices;
            keep_exact_result(inputs, prepared);
            return round_result(inputs, prepared, clock);
        }

        // the last part of Compute, from the exact result on: Result is rounded and, with SafeRounding, repaired and judged. ComputeFrom runs it on the exact result that another boolean kept
        [MethodImpl(JitHints.Optimize)]
        bool round_result(List<DMesh3> inputs, PreparedInput[] prepared, PhaseClock clock)
        {
            if (SafeRounding) {
                Index3i[] beforeTris = null;
                TriangleProvenance[] beforeProv = null;
                int[] beforeGroup = null;
                Vector3d[] beforeVerts = null;
                if (TrackFaceProvenance || PreserveTriangleGroups) {
                    int maxT = Result.MaxTriangleID;
                    beforeTris = new Index3i[maxT];
                    for (int tid = 0; tid < maxT; ++tid)
                        beforeTris[tid] = Result.IsTriangle(tid) ? Result.GetTriangle(tid) : new Index3i(-1, -1, -1);
                    if (TrackFaceProvenance) {
                        beforeProv = ResultProvenance;
                    } else {
                        beforeGroup = new int[maxT];
                        for (int tid = 0; tid < maxT; ++tid)
                            if (Result.IsTriangle(tid))
                                beforeGroup[tid] = Result.GetTriangleGroup(tid);
                        int maxV = Result.MaxVertexID;
                        beforeVerts = new Vector3d[maxV];
                        for (int vid = 0; vid < maxV; ++vid)
                            if (Result.IsVertex(vid))
                                beforeVerts[vid] = Result.GetVertex(vid);
                    }
                }
                SourceSnapshot beforeSources = Sources != null ? snapshot_sources() : null;
                bool[] fixedV = resultFixed;
                int[] pointId = resultPointId;
                // (the exact result before the repair, for the retry: only kept with the option on)
                bool last = RoundingRetryOrders <= 0 && RoundingLastOrders > 0;
                // (and where the solid touches itself, for the retries of a result that is left crossed there, #3379)
                bool cure = RoundingConflictSearch != false && repeats_a_point(pointId);
                // (the leftover cure goes on where this repair ends. Only what one of these can answer it leaves to them, and comes after them, in a repair of its own: a result
                // that is clean without it stays the same)
                DMesh3 beforeRepair = RoundingRetryOrders > 0 || last || cure ? new DMesh3(Result, false, MeshComponents.VertexNormals) : null;
                Rounding = new MeshRoundingRepair(Result) {
                    SharedPositionsTouch = true, FixedVertexF = (v) => v < fixedV.Length && fixedV[v], FixedWhereCoarse = false,
                    RemoveMisplacedParts = true,
                    PointIdF = (v) => v < pointId.Length ? pointId[v] : -1, ConflictSearch = RoundingConflictSearch ?? StrictRounding, MovePointsAtOpenEdges = leftover_cure_on,
                    OpenEdgeMaxPairTests = RoundingLeftoverCureMaxPairTests,
                    LeaveDegenerateToOthers = last ? LastOrdersMostDegenerate : RoundingRetryOrders > 0 ? RetryMostDegenerate : 0, LeaveCrossedToOthers = cure,
                    CureCrossedContacts = RoundingConflictSearch != false, CureCrossedBesideDegenerate = cure && RoundingRetryOrders <= 0 && last == false,
                    // (the input points are doubles, so the rounding leaves them where they are: the triangles with three
                    // of them are exact triangles of the arrangement)
                    ExactVertexF = (v) => v < fixedV.Length && fixedV[v],
                    UlpFactor = StrictRounding ? 0 : RoundingUlpFactor, AbsoluteTolerance = StrictRounding ? 0 : RoundingAbsoluteTolerance,
                    MaxDisplacement = RoundingMaxDisplacement, DegenerateArea = RoundingDegenerateArea, DegenerateAreaDiagonal = RoundingDegenerateDiagonal, MaxPairTests = RoundingMaxPairTests, PairTestsDefectScale = RoundingPairTestsDefectScale, PairTestsMaxGrowth = RoundingPairTestsMaxGrowth,
                    // (#985: where an exact input is itself thin or tiny, a result of thin pieces only is that input's
                    // shape, not slivers of nearly coincident surfaces: it is kept, and counted. Whether an input is tiny is
                    // judged at the clean check's 1e-12, not at RoundingDegenerateArea (#2145): a property of the input)
                    KeepWhenEmptied = inputs.Exists(m => MeshRoundingRepair.IsThinOrTiny(m, RoundingMaxDisplacement, 1e-12))
                };
                // (degenerate triangles alone are answered by the retries below, where they are asked for: such a call keeps its result)
                Rounding.JointSampleDegenerateOnly = RoundingRetryOrders <= 0;
                Rounding.JointSampleLong = last;
                if (FirstRepairMaxPassesForTests >= 0)
                    Rounding.MaxPasses = FirstRepairMaxPassesForTests;
                if (FirstRepairMaxDisplacementForTests >= 0)
                    Rounding.MaxDisplacement = FirstRepairMaxDisplacementForTests;
                // (for the leftover cure alone only where the rounding left a defect: most results have none)
                if (leftover_cure_on && beforeRepair == null)
                    Rounding.BeforeEdits = () => beforeRepair = new DMesh3(Result, false, MeshComponents.VertexNormals);
                Rounding.Apply();
                Rounding.BeforeEdits = null;
                MeshRoundingRepair first = Rounding;
                if (leftover_cure_on && beforeRepair != null && first.OpenEdgesLeftAnotherKind && Cancellation.IsCancellationRequested == false)
                    without_leftover_cure(beforeRepair);
                // (the orders run without the conflict search first, #2978: a call that one of them answers keeps its result. Only if all of them fail, those that left a crossing
                // or a contact, the only runs that the search can change, run once more with it)
                if (last && retry_eligible(Rounding, LastOrdersMostDegenerate) && Cancellation.IsCancellationRequested == false)
                    last_orders(beforeRepair, Math.Min(3, RoundingLastOrders));
                int orders = beforeRepair != null && last == false ? Math.Max(0, Math.Min(3, RoundingRetryOrders)) : 0;
                bool search = Rounding.ConflictSearch;
                var conflictLeft = new bool[orders + 1];
                for (int run = 1; run <= (search ? 2 * orders : orders) && retry_eligible(Rounding) && Cancellation.IsCancellationRequested == false; ++run) {
                    bool again = run > orders;
                    int variant = again ? run - orders : run;
                    if (again && conflictLeft[variant] == false)
                        continue;
                    DMesh3 keepFailed = Result;
                    MeshRoundingRepair failed = Rounding;
                    Result = new DMesh3(beforeRepair, false, MeshComponents.VertexNormals);
                    Rounding = retry_repair(Result, failed, variant, again);
                    ++RetryRunsForTests;
                    if (RetryMaxPassesForTests >= 0)
                        Rounding.MaxPasses = RetryMaxPassesForTests;
                    if (RetryMaxDisplacementForTests >= 0)
                        Rounding.MaxDisplacement = RetryMaxDisplacementForTests;
                    RetryOrdersForTests.Add(again ? -variant : variant);
                    Rounding.Apply();
                    bool left = again == false && ((RetryCrossingLeftForTests >> variant) & 1) != 0;
                    if (Rounding.IsClean == false || left) {
                        // (not better: the first run's result and diagnosis stay)
                        conflictLeft[variant] = left || Rounding.RemainingIntersections > 0 || Rounding.RemainingFalseContacts > 0;
                        Result = keepFailed;
                        Rounding = failed;
                    } else {
                        Counts["rounding_retries"] = variant;
                    }
                }
                // (what the leftover cure left is no case for these five repairs: it had crossings or contacts before, and the cure's own search tried the crossed sheets)
                if (cure && (leftover_cure_on == false || first.OpenEdgesLeftToOthers) && crossed_only(Rounding) && Cancellation.IsCancellationRequested == false)
                    crossed_orders(beforeRepair);
                if (leftover_cure_on) {
                    Counts["rounding_leftover_pair_tests"] = first.OpenEdgePairTests;
                    if (beforeRepair != null && first.OpenEdgesLeftToOthers && first.KeptWhenEmptied == 0 && defects_left(Rounding) > 0 && Cancellation.IsCancellationRequested == false)
                        leftover_cure(beforeRepair);
                }
                if (ResultExactVertices != null)
                    ResultExactVertices = Rounding.with_points_of_copies(ResultExactVertices, pointId);
                clock.Lap("rounding");
                if (Cancellation.IsCancellationRequested)
                    return cancelled();
                Counts["rounding_intersections"] = Rounding.InitialIntersections;
                Counts["rounding_degenerate"] = Rounding.InitialDegenerate;
                Counts["rounding_edits"] = Rounding.Collapses + Rounding.Flips + Rounding.Moves + Rounding.Zips + Rounding.VertexRemovals;
                Counts["rounding_removed_triangles"] = Rounding.RemovedTriangles;
                Counts["rounding_removed_components"] = Rounding.RemovedComponents;
                Counts["rounding_removed_resolvable"] = Rounding.RemovedResolvable;
                Counts["rounding_vertex_removals"] = Rounding.VertexRemovals;
                Counts["rounding_false_contacts"] = Rounding.InitialFalseContacts;
                Counts["rounding_crossed_contacts"] = Rounding.InitialCrossedContacts;
                Counts["rounding_scale_disparity"] = Rounding.ScaleDisparity;
                Counts["rounding_scale_not_finite"] = Rounding.ScaleNotFinite ? 1 : 0;
                Counts["rounding_outside_range"] = Rounding.OutsideRange ? 1 : 0;
                if (TrackFaceProvenance) {
                    rederive_provenance(prepared, beforeTris, beforeProv);
                    RoundingProvenance = ResultProvenance;
                } else if (PreserveTriangleGroups) {
                    rederive_groups(beforeTris, beforeVerts, beforeGroup);
                }
                if (beforeSources != null) {
                    Sources = sources_after_rounding(prepared, beforeSources);
                    RoundingSources = Sources;
                }
                if (StrictRounding && Rounding.IsClean == false && AcceptThinRemovedThickness > 0 && Rounding.OnlyThinRemovedBlocks(AcceptThinRemovedThickness, out double acceptedVolume)) {
                    roundingAcceptedThin = true;
                    AcceptedRemovedVolume = acceptedVolume;
                    Counts["rounding_accepted_removed"] = Rounding.RemovedResolvable;
                }
                if (StrictRounding && AcceptInputDegenerates && Rounding.RemainingDegenerate > 0) {
                    int fromInputs = Rounding.DegenerateLeftFromInputs(Meshes ?? new List<DMesh3>() { MeshA, MeshB });
                    if (fromInputs > 0 && Rounding.OnlyResiduesBlock(AcceptThinRemovedThickness, fromInputs, out double lost)) {
                        AcceptedInputDegenerates = fromInputs;
                        AcceptedRemovedVolume = lost;
                        Counts["rounding_accepted_input_degenerate"] = fromInputs;
                    }
                }
                if (StrictRounding && Rounding.IsClean == false && roundingAcceptedThin == false && AcceptedInputDegenerates == 0) {
                    // (the head names a removed component that its coordinates resolve where nothing else remains, and the place of a defect is
                    // given where one is located: #1805)
                    Rounding.DescribeBlocker(out string head, out string at);
                    Error = string.Format(System.Globalization.CultureInfo.InvariantCulture,
                        "rounding not clean within the bound {0:G3}: {1}{2} intersecting pairs, {3} degenerate triangles, {4} contacts made by the rounding left{5}; the smallest edit rejected by the bound needed {6:G3}; {7} components kept that the bound took as thin (scale disparity); {8} components removed that their coordinates resolve (still defective, or changed by the repair){9}",
                        new object[] { Rounding.MaxLength, head, Rounding.RemainingIntersections, Rounding.RemainingDegenerate, Rounding.RemainingFalseContacts, at, Rounding.SmallestRejectedDrift, Rounding.ScaleDisparity, Rounding.RemovedResolvable, (Rounding.ScaleNotFinite ? "; the scale is not finite (a diagonal overflows), every edit rejected" : "") + (Rounding.OutsideRange ? "; the coordinates are outside the supported range (2^-200 .. 2^200), the rounding did not run" : "") + (Rounding.EvaluationLimitReached ? "; the repair stopped at its effort limit: the smallest rejected edit is the smallest of those proposed before it" : "") });
                    if (AcceptThinRemovedThickness > 0 && Rounding.RemovedResolvable > 0)
                        Error = Rounding.WithRemovedResolvable(Error);
                    Result = null;
                    ResultProvenance = null;
                    Sources = null;
                    Status = BooleanStatus.RoundingNotClean;
                    return false;
                }
            }
            Contacts = count_contacts(Result);
            Counts["contacts"] = Contacts;
            openWithoutEffect = classifiedWithoutEffect;        // (every path to here has run classify to its end)
            Status = BooleanStatus.Success;
            return true;
        }

        // ---- the rounding once more with other settings (#1806) ----

        /// <summary>
        /// Compute keeps a copy of the exact result from before the rounding, so that ComputeFrom of another boolean can round it with other settings. Not kept (ComputeFrom is not possible) without
        /// SafeRounding, and with TrackFaceProvenance, TrackSources, PreserveTriangleGroups, ComputeExactVertices or RecordCertificate, whose outputs the rounding rewrites
        /// </summary>
        internal bool KeepExactResult;

        sealed class ExactState
        {
            public DMesh3 Mesh;
            public List<DMesh3> Inputs;
            public PreparedInput[] Prepared;
            public Dictionary<string, long> Counts;
        }
        ExactState exactResult;

        /// <summary> whether the last Compute kept its exact result </summary>
        internal bool HasExactResult { get { return exactResult != null; } }

        void keep_exact_result(List<DMesh3> inputs, PreparedInput[] prepared)
        {
            if (KeepExactResult && SafeRounding && TrackFaceProvenance == false && TrackSources == false && PreserveTriangleGroups == false && ComputeExactVertices == false && RecordCertificate == false)
                exactResult = new ExactState { Mesh = new DMesh3(Result, false, MeshComponents.VertexNormals), Inputs = inputs, Prepared = prepared, Counts = new Dictionary<string, long>(Counts) };
        }

        /// <summary> Lets go of what the last Compute holds besides its results and the exact result: the arrangement </summary>
        internal void ReleaseArrangement()
        {
            arr = null;
        }

        /// <summary>
        /// Whether asked, a boolean that is not computed yet, has the same exact result as this one: both have the same operands and covered lines, bit for bit, and the same settings of everything
        /// before the rounding that MeshMiteredOffset sets. Its core (CoverCore) is a function, so the caller compares what that is made of
        /// </summary>
        internal bool SameBeforeRounding(ExactMeshBoolean asked)
        {
            return asked.TrackSources == false && Operation == asked.Operation && SafeRounding == asked.SafeRounding && AllowOpenMeshes == asked.AllowOpenMeshes && CountInsideOutCells == asked.CountInsideOutCells && RefuseInsideOutInputs == asked.RefuseInsideOutInputs
                && MaxPieces == asked.MaxPieces && CellGraphMinMeshes == asked.CellGraphMinMeshes && CellGraphMinPatches == asked.CellGraphMinPatches && CullOutsideA == asked.CullOutsideA
                && OnlyAskCovers == asked.OnlyAskCovers && CoverMinCrossings == asked.CoverMinCrossings && CoverMaxCrossings == asked.CoverMaxCrossings && CoversMayBeNegative == asked.CoversMayBeNegative
                && (CoverCore is null) == (asked.CoverCore is null) && (CoreAgrees is null) == (asked.CoreAgrees is null)
                && Meshes == null && asked.Meshes == null && WindingPredicate is null && asked.WindingPredicate is null
                && same_bits(MeshA, asked.MeshA) && same_bits(MeshB, asked.MeshB) && same_bits(CoverMesh, asked.CoverMesh);
        }

        /// <summary>
        /// Compute, where kept is a computed boolean with kept.SameBeforeRounding(this) that HasExactResult: its exact result is rounded with the settings of this boolean instead of computing
        /// it again. Every output is that of Compute, but PhaseMilliseconds has the time of the rounding only and Arrangement stays null. kept is not changed
        /// </summary>
        internal bool ComputeFrom(ExactMeshBoolean kept)
        {
            if (kept.exactResult == null)
                throw new InvalidOperationException("ExactMeshBoolean.ComputeFrom: no exact result was kept");
            take_exact_result(kept);
            PhaseMilliseconds = new Dictionary<string, long>(PhaseNamesForTests);
            PhaseAllocatedBytes = new Dictionary<string, long>();
            if (Cancellation.IsCancellationRequested)
                return cancelled();
            return round_result(kept.exactResult.Inputs, kept.exactResult.Prepared, new PhaseClock(PhaseMilliseconds, PhaseAllocatedBytes));
        }

        // the state of this boolean, not computed yet, as it is before round_result: what Compute of kept found up to there
        // (MeshMiteredOffsetExactReuseTests compares every field with that of a boolean that computed it itself)
        void take_exact_result(ExactMeshBoolean kept)
        {
            Result = new DMesh3(kept.exactResult.Mesh, false, MeshComponents.VertexNormals);
            Counts = new Dictionary<string, long>(kept.exactResult.Counts);
            resultFixed = kept.resultFixed;
            resultPointId = kept.resultPointId;
            classifiedWithoutEffect = kept.classifiedWithoutEffect;
            IntersectingPairs = kept.IntersectingPairs;
            SelfIntersectingPairs = kept.SelfIntersectingPairs;
            NonManifoldEdges = kept.NonManifoldEdges;
            NonManifoldTriangles = kept.NonManifoldTriangles;
            DroppedTriangles = kept.DroppedTriangles;
            SplitNonManifoldEdges = kept.SplitNonManifoldEdges;
            ConflictEdges = kept.ConflictEdges;
            SplitBowtieVertices = kept.SplitBowtieVertices;
            Patches = kept.Patches;
            RemovedVertices = kept.RemovedVertices;
            SimplifyParallelComponents = kept.SimplifyParallelComponents;
            SimplifyKernelFallbacks = kept.SimplifyKernelFallbacks;
            SimplifyRemoveDegreeSum = kept.SimplifyRemoveDegreeSum;
            SimplifyDelaunayScans = kept.SimplifyDelaunayScans;
            ArrangementPreDecidedPairs = kept.ArrangementPreDecidedPairs;
            ArrangementUsedPrecomputedSelfPairs = kept.ArrangementUsedPrecomputedSelfPairs;
            UsedCovers = kept.UsedCovers;
            CoverCrossings = kept.CoverCrossings;
            CoverDeepCrossings = kept.CoverDeepCrossings;
            UsedCore = kept.UsedCore;
            CoreFellBack = kept.CoreFellBack;
            CoreCulled = kept.CoreCulled;
            CullDropped = kept.CullDropped;
            UsedCellGraph = kept.UsedCellGraph;
            CellGraphPatches = kept.CellGraphPatches;
            CellGraphCells = kept.CellGraphCells;
            CellGraphAnchorRays = kept.CellGraphAnchorRays;
            CellGraphChainReused = kept.CellGraphChainReused;
            CellGraphFastCase1 = kept.CellGraphFastCase1;
            CellGraphFastCase2 = kept.CellGraphFastCase2;
            CellGraphRadialFallbacks = kept.CellGraphRadialFallbacks;
            PatchWindingEvaluated = kept.PatchWindingEvaluated;
            ReorientedTriangles = kept.ReorientedTriangles;
            InsideOutCells = kept.InsideOutCells;
            InsideOutUndecided = kept.InsideOutUndecided;
            InsideOutCellsOfInput = kept.InsideOutCellsOfInput;
            WindingOutsideZeroOneOfInput = kept.WindingOutsideZeroOneOfInput;
            ExactWindingA = kept.ExactWindingA;
            ExactWindingB = kept.ExactWindingB;
            ExactWinding = kept.ExactWinding;
            OpenBoundarySegments = kept.OpenBoundarySegments;
        }

        /// <summary> the same vertices and triangles under the same ids, coordinates bit for bit; also true for null and null </summary>
        internal static bool same_bits(DMesh3 a, DMesh3 b)
        {
            if (a == null || b == null)
                return a == null && b == null;
            if (a.MaxVertexID != b.MaxVertexID || a.MaxTriangleID != b.MaxTriangleID || a.VertexCount != b.VertexCount || a.TriangleCount != b.TriangleCount)
                return false;
            for (int v = 0; v < a.MaxVertexID; ++v) {
                if (a.IsVertex(v) != b.IsVertex(v))
                    return false;
                if (a.IsVertex(v) == false)
                    continue;
                Vector3d p = a.GetVertex(v), q = b.GetVertex(v);
                for (int k = 0; k < 3; ++k)
                    if (BitConverter.DoubleToInt64Bits(p[k]) != BitConverter.DoubleToInt64Bits(q[k]))
                        return false;
            }
            for (int t = 0; t < a.MaxTriangleID; ++t) {
                if (a.IsTriangle(t) != b.IsTriangle(t))
                    return false;
                if (a.IsTriangle(t) == false)
                    continue;
                Index3i f = a.GetTriangle(t), g = b.GetTriangle(t);
                if (f.a != g.a || f.b != g.b || f.c != g.c)
                    return false;
            }
            return true;
        }

        //  <summary>
        //  The mesh with each component (triangles connected across edges with exactly two triangles, by vertex
        //  position, so unwelded copies of a vertex count as the same) oriented consistently, keeping the
        //  orientation of the larger part by area (ties within a relative 1e-9: of its first triangle); mesh itself if
        //  nothing changes.
        //  Components that cannot be oriented (Moebius strips) are left as they are.
        //  </summary>
        //  <param name="mesh">the mesh</param>
        //  <param name="flipped">the number of triangles flipped (0 when the mesh itself is returned)</param>
        //  <param name="flippedInClosed">of those, the triangles of components that are closed by themselves once oriented
        //  (winding-closed as a mesh of their own): there the flip decided which side is inside</param>
        [MethodImpl(JitHints.Optimize)]
        static DMesh3 oriented(DMesh3 mesh, int[] pos, out int flipped, out int flippedInClosed, NestingContext nest = null)
        {
            flipped = 0;
            flippedInClosed = 0;
            List<(List<int> component, int flips)> changed = null;
            // (vertices welded by position: pos; the triangles at each undirected edge, by welded vertices)
            EdgeTable edges = EdgeTable.Build(mesh, pos);
            // (ByNesting: a mesh that is closed modulo 2, by the parity of its triangles at each edge; any other is oriented
            // by area as before)
            if (nest != null && edges.Even) {
                nest.Begin();
                if (nest.Stopped)
                    return mesh;
            }
            else
                nest = null;
            Index3i[] wtri = edges.Welded;
            int[] nbr = edges.Neighbour;
            int maxT = mesh.MaxTriangleID;
            var flipT = new bool[maxT];
            var seen = new bool[maxT];
            var component = new List<int>();
            var stack = new Stack<int>();
            List<int> toFlip = null;
            foreach (int root in mesh.TriangleIndices()) {
                if (seen[root])
                    continue;
                component.Clear();
                bool orientable = true;
                seen[root] = true;
                stack.Push(root);
                while (stack.Count > 0) {
                    int t = stack.Pop();
                    component.Add(t);
                    Index3i f = wtri[t];
                    for (int k = 0; k < 3; ++k) {
                        int u = f[k], v = f[(k + 1) % 3];
                        if (u == v)
                            continue;
                        int o = nbr[3 * t + k];
                        if (o < 0 || o == t)
                            continue;
                        // the neighbour runs the edge u -> v the same way: one of the two is flipped
                        bool want = flipT[t] ^ runs(wtri[o], u, v);
                        if (seen[o]) {
                            if (flipT[o] != want)
                                orientable = false;
                            continue;
                        }
                        seen[o] = true;
                        flipT[o] = want;
                        stack.Push(o);
                    }
                }
                if (orientable == false) {
                    if (nest != null && nest.Embedded)
                        nest.Unorientable++;
                    continue;
                }
                double flippedArea = 0, keptArea = 0;
                foreach (int t in component) {
                    if (flipT[t]) flippedArea += mesh.GetTriArea(t); else keptArea += mesh.GetTriArea(t);
                }
                // (nearly equal areas: the first triangle keeps its orientation, so that the choice does not depend on
                // the rounding of the areas, eg under a rotation)
                bool invert = flippedArea - keptArea > 1e-9 * (flippedArea + keptArea);
                // (ByNesting of an embedded mesh: by the parity of the crossings of one ray, not by area; one that is not embedded
                // keeps the area rule, which is only used to count the triangles that disagree: it flips none of a component
                // that is oriented consistently, and nest.Inconsistent refuses the others)
                if (nest != null && nest.Embedded)
                    invert = nest.Invert(component, flipT);
                int flips = 0;
                foreach (int t in component)
                    if (flipT[t] != invert) {
                        (toFlip ?? (toFlip = new List<int>())).Add(t);
                        flips++;
                    }
                if (nest != null && nest.Embedded == false && flips > 0)
                    nest.Inconsistent += flips;
                // (not embedded, oriented consistently as given, and enclosing a negative volume: an inside-out solid, or the wall of a
                // cavity; which, is a question of nesting, which the parity of crossings cannot answer in a mesh that is not embedded)
                if (nest != null && nest.Embedded == false && flips == 0 && negative_volume(mesh, component))
                    nest.NegativeVolume++;
                if (flips > 0)
                    (changed ?? (changed = new List<(List<int>, int)>())).Add((new List<int>(component), flips));
            }
            if (toFlip == null)
                return mesh;
            var copy = new DMesh3(mesh, false, MeshComponents.None);
            foreach (int t in toFlip)
                copy.ReverseTriOrientation(t);
            flipped = toFlip.Count;
            // (a component closed by itself: its flips decided which side is inside, whatever else the mesh has, eg a stray
            // open triangle elsewhere)
            foreach (var (comp, flips) in changed)
                if (IsWindingClosed(new DSubmesh3(copy, comp.ToArray()).SubMesh))
                    flippedInClosed += flips;
            return copy;
        }
    }
}
