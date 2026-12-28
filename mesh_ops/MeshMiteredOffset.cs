// Copyright (c) geometry3Sharp contributors. Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1.0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics.CodeAnalysis;
using System.Threading;
using g3;

namespace gs
{
    /// <summary>
    /// Feature-preserving mitered (point-to-plane) offsetting and open-sheet thickening based on the explicit
    /// per-element offset polyhedra and exact arrangement/winding-number union framework of Cao et al.
    /// (arXiv:2412.15564 / ACM TOG, SIGGRAPH 2026, "Feature-Preserving Offset Meshing").
    ///
    /// Unlike Euclidean offsetting (<see cref="MeshOffset"/>) or alpha wrapping (<see cref="MeshAlphaWrap"/>),
    /// which round convex edges and corners by a sphere of radius Distance, a mitered offset keeps planar faces
    /// planar and extends convex creases and corners to the exact intersection of the shifted face planes
    /// (clamped by <see cref="MiterLimit"/> to prevent unbounded spikes at acute angles).
    ///
    /// Modes (<see cref="OffsetModes"/>):
    ///   - <see cref="OffsetModes.Outward"/>: outward mitered offset of a closed, positively oriented solid by Distance &gt; 0
    ///     (exact union of the input, per-face outward prisms, convex edge miter wedges, and convex corner polyhedra).
    ///   - <see cref="OffsetModes.Inward"/>: inward mitered inset of a closed, positively oriented solid by Distance &gt; 0
    ///     (exact difference of the input minus inward face prisms, reflex edge miter wedges, and reflex corner polyhedra).
    ///   - <see cref="OffsetModes.DoubleSided"/>: symmetric thickening of an open CAD sheet, shell, or arbitrary triangle
    ///     soup by +/-Distance (total wall thickness 2 * Distance) into a closed, 2-manifold solid with crisp planar faces
    ///     and sharp mitered convex and concave creases. For closed solids that neither overlap nor touch along an edge it is the outward offset minus the inward one.
    ///
    /// Input vertices are welded by exact position so unwelded soups (e.g. STL) are handled identically to welded meshes.
    /// Closed inputs with overlapping or nested same-orientation shells (winding &gt;= 2) are resolved once via exact
    /// self-union before offsetting; negative-winding (inside-out) regions are refused with <see cref="OffsetStatus.InsideOut"/>.
    /// Uncancelled degenerate/sliver triangles are refused with <see cref="OffsetStatus.InvalidInput"/> across all modes.
    /// Scale invariance: the input is processed in a power-of-two normalized frame centered per-axis on the triangle
    /// bounding box midpoint only where subtracting it is IEEE-exact for every used vertex (unshifted on other axes),
    /// so 2^k scalings of the mesh and Distance produce 2^k times the result bit for bit (exact down to the IEEE-754
    /// normal range; coordinates with |v - origin| &lt; 2^(scaleExp - 1022) underflow in ScaleB).
    /// Output verification: when <see cref="SafeRounding"/> is true, the boolean runs with strict rounding tied to Distance
    /// (`min(1e-5, 0.05 * Distance / diag)`), every result vertex distance to the input is verified within
    /// `[0.95 * Distance, MiterLimit * sqrt(3) * 1.05 * Distance]` (with DoubleSided flat rim vertices exempted along
    /// open boundary edges), and the returned world-coordinate mesh is verified closed, 2-manifold, positively oriented,
    /// and free of degenerate triangles and crossing self-intersections (exact touching contacts where offset shells meet
    /// are split into manifold pairs and counted in <see cref="Contacts"/>).
    /// Cost: all offset polyhedra enter one exact arrangement. Where Distance exceeds the local thickness of a finely
    /// tessellated sharp feature (eg Inward on a needle-like cone tip), all n polyhedra around it overlap. The cut lines inside them are left out
    /// there, so the pieces grow about with the result, the pairs of triangles still as n^2; <see cref="MaxPieces"/> refuses
    /// inputs with more pieces early with <see cref="OffsetStatus.BudgetExceeded"/>.
    /// Exception: an Inward inset of a convex solid is computed directly, in linear time, as the intersection of its face
    /// planes moved inward by Distance (see "The convex Inward inset" in the source for the proof and the tolerance): a needle cone of 32 slices
    /// takes milliseconds instead of 50 s. The result is the same solid with another triangulation (one face per plane, a fan of triangles); a
    /// non-convex needle takes the arrangement.
    /// Coplanar cleanup: when <see cref="SimplifyFlatRegions"/> is true (default), redundant vertices inside flat offset faces and along
    /// straight creases between two flat faces are removed after the exact boolean under a deterministic linear work budget, keeping boundary edges,
    /// non-manifold edges, and exact touching-contact vertices/edges locked and rolling back to the unsimplified mesh if any post-check fails.
    /// Usage: set the fields, call <see cref="Compute"/>, and read <see cref="Result"/> and <see cref="Status"/>.
    /// <see cref="Compute"/> can be called repeatedly on the same instance after changing parameters.
    /// In <see cref="OffsetModes.DoubleSided"/> mode on closed meshes where smooth interior regions qualify,
    /// shared-wall bisector-cap cells with bit-exact wall cancellation replace overlapping prisms,
    /// wedges, and corners before the boolean; open sheets and low-yield meshes stay on the standard path.
    /// </summary>
    [Experimental("G3EXP005")]
    public partial class MeshMiteredOffset
    {
        /// <summary> Offset direction / shell mode. </summary>
        public enum OffsetModes
        {
            /// <summary> Outward mitered offset of a closed solid by +Distance. </summary>
            Outward = 0,
            /// <summary> Inward mitered inset of a closed solid by Distance. </summary>
            Inward = 1,
            /// <summary> Symmetric double-sided thickening of an open sheet/shell or soup by +/-Distance (thickness 2 * Distance). </summary>
            DoubleSided = 2
        }

        /// <summary> Result status of <see cref="Compute"/>. </summary>
        public enum OffsetStatus
        {
            /// <summary>
            /// <see cref="Result"/> is set: closed, 2-manifold, positively oriented solid free of crossing self-intersections
            /// and degenerate triangles (when <see cref="SafeRounding"/> is true; exact touching contacts are counted in <see cref="Contacts"/>).
            /// </summary>
            Success = 0,
            /// <summary> Null or empty mesh, all degenerate triangles, uncancelled sliver triangles, unresolvable self-overlapping input, non-finite coordinates, or extent outside [2^-900, 2^900]. </summary>
            InvalidInput = 1,
            /// <summary> Outward or Inward mode was requested on a mesh that is not closed in the winding sense (open or inconsistently oriented). </summary>
            NotClosed = 2,
            /// <summary> Outward or Inward mode was requested on a closed mesh with an inside-out shell. </summary>
            InsideOut = 3,
            /// <summary> Invalid Mode, Distance &lt;= 0 or below world floating-point resolution / outside [1e-12, 1e6/MiterLimit] of extent, MiterLimit outside [1, 1e4], or negative MaxPieces. </summary>
            InvalidParameters = 4,
            /// <summary> Inward inset consumed the entire solid cleanly (empty result); Compute() returns true for it (unlike MeshOffset.Status.Empty) </summary>
            Empty = 5,
            /// <summary> Exact arrangement / boolean, strict safe rounding, or world-coordinate cleanliness verification failed (see <see cref="Error"/>). </summary>
            Failed = 6,
            /// <summary> Cancelled via <see cref="Cancellation"/>. </summary>
            Cancelled = 7,
            /// <summary>
            /// <see cref="MaxPieces"/> is positive and the exact boolean of the offset polyhedra would have more pieces than
            /// that (found before its triangulation; <see cref="Error"/> names the predicted count). <see cref="Result"/> is null.
            /// </summary>
            BudgetExceeded = 8
        }

        /// <summary> Input mesh (never modified). Isolated vertices are ignored; coincident vertices are welded by exact position. </summary>
        public DMesh3 Mesh;
        /// <summary> Offset mode (default <see cref="OffsetModes.Outward"/>). </summary>
        public OffsetModes Mode = OffsetModes.Outward;
        /// <summary> Positive offset distance (half-thickness in <see cref="OffsetModes.DoubleSided"/> mode). </summary>
        /// <remarks>
        /// The supported range is [1e-12, 1e6 / MiterLimit] of the mesh extent, and at least 1024 ulp of the world coordinates.
        /// With <see cref="SafeRounding"/>, small distances also have a lower limit that depends on the part.
        /// - An axis-aligned box, or one rotated about a coordinate axis, is offset cleanly down to 1e-9 of its diagonal.
        /// - An acute part, or a box in a general rotation, down to about 3e-6 to 2e-5 of its diagonal. Below that, its offset keeps slivers under the degenerate area
        ///   of <see cref="MeshRobustRepair.NotCleanReason"/> (1e-12 diagonal^2), and the result is refused with <see cref="OffsetStatus.Failed"/>;
        ///   <see cref="Error"/> names this cause.
        /// The limits are measured with <see cref="SimplifyFlatRegions"/> = true (the default) and are relative to the diagonal, so they are the same at any scale and at UTM coordinates. <c>SafeRounding = false</c> returns the
        /// exact boolean without these checks.
        /// </remarks>
        public double Distance;
        /// <summary>
        /// Maximum miter extrusion ratio relative to <see cref="Distance"/> (must be in [1, 1e4], default 4.0).
        /// Acute convex creases and corners whose exact miter distance exceeds MiterLimit * Distance are bevel-clamped.
        /// Triangles that a damaged mesh folds back onto their neighbours are such creases: they get a tip up to MiterLimit * Distance long that looks like a spike. Repair the mesh first
        /// (<see cref="MeshRobustRepair"/>), that removes them.
        /// </summary>
        public double MiterLimit = 4.0;
        /// <summary> Strict safe rounding and world-coordinate cleanliness verification (default true). </summary>
        public bool SafeRounding = true;
        /// <summary>
        /// Opt-in (default false): lets an <see cref="OffsetModes.Outward"/> offset use the certified octree drop of buried
        /// prisms, wedges and corners (replaced by cuboid fillers). The result is the same solid, the triangulation may differ, and
        /// the octree costs about 0.1 s per call, so it is off until a sweep shows that it pays off. The default Outward output
        /// is the output without the drop. <see cref="OffsetModes.Inward"/> always uses it (see the contouring guide).
        /// </summary>
        public bool OutwardOctreeDrop = false;
        /// <summary>
        /// Optional budget of the exact boolean of the offset polyhedra: the largest number of arrangement pieces
        /// (<see cref="ExactMeshBoolean.MaxPieces"/>) it takes on. With more, <see cref="Compute"/> stops before the
        /// triangulation and returns <see cref="OffsetStatus.BudgetExceeded"/> (no partial result). 0 (the default): no limit,
        /// the result is the same as without this option. Must not be negative.
        /// The cost of the boolean grows with the pieces. For most inputs they grow about linearly with the triangle count, but
        /// where <see cref="Distance"/> exceeds the local thickness of a finely tessellated sharp feature (an <see cref="OffsetModes.Inward"/>
        /// inset of a needle-like cone tip), every face polyhedron around it overlaps every other and the pieces grow as n^3:
        /// for a cone of radius 1 and tip radius 0.01, inset by 0.05, 8 / 16 / 24 / 32 slices give about 25 thousand / 190
        /// thousand / 640 thousand / 1.5 million pieces and 0.75 / 6 / 21 / 50 s. A budget of a few hundred thousand
        /// pieces refuses such inputs within about a second.
        /// </summary>
        public long MaxPieces = 0;
        /// <summary>
        /// When true (default), removes redundant vertices inside flat offset faces and along straight creases
        /// between flat faces after the exact boolean, preserving seams, non-manifold/contact edges,
        /// cleanliness, and distance bounds.
        /// </summary>
        public bool SimplifyFlatRegions = true;

        /// <summary>
        /// the retry of the rounding repair (#2641, ExactMeshBoolean.RoundingRetryOrders): where the repair of the exact boolean ends with 1 to 5
        /// degenerate triangles, it is run again with another edit order, up to this many times (0 to 3). Off (0) by default: the result of every
        /// input that succeeds stays the same bit for bit, a retry only turns a RoundingNotClean refusal into a result. With the option on, every boolean keeps a copy of its exact result before the repair; a retry costs up to three more
        /// repairs per boolean, on the refusals only
        /// </summary>
        public int RepairRetryOrders = 0;
        // test seam (#2641): called with every exact boolean this offset creates for its steps, before it runs
        internal Action<ExactMeshBoolean> BooleanCreatedHook;
        ExactMeshBoolean track_boolean(ExactMeshBoolean b) { BooleanCreatedHook?.Invoke(b); return b; }
        /// <summary> Optional cancellation token propagated through polyhedron generation and <see cref="ExactMeshBoolean"/>, and checked around world-space rounding repair. </summary>
        public CancellationToken Cancellation = CancellationToken.None;

        // (#1806) the convex fast path's constants. All are relative to Distance (d) or to the ulp of the world coordinates, so every one is 2^k invariant.
        // Convexity tolerance tau, the depth by which a vertex may lie on the outer side of a face for the solid still to count as convex:
        //   tau = min(1e-2 d, max(1e-6 d, 64 ulp)), ulp the ulp of the largest world coordinate in the work frame (the rounding of the input's own coordinates).
        // 1e-6 d is the floor for an input at the origin (a rotated box: 1e-16 relative). The ulp term follows the input's precision: rounding to nearest moves a
        // coordinate by at most half an ulp, a vertex by at most sqrt(3)/2 ulp; the plane of a face through three such corners moves at a vertex of the face's
        // diameter L and smallest altitude w by at most (1 + 2 L / w) times that, so a face of L / w up to 36 (the cone of #1806 has 16, a measured 7.3 ulp in the
        // rotated, scale 1e-3, UTM frame: 6.8e-9 at coordinates of 5.6e6) is covered by 64 ulp, a power of two; slenderer faces take the general path, which is never wrong.
        // The convexity test checks every vertex against every face, so the length that matters is not the face's own diameter but the distance from the face to the tested
        // vertex, up to the extent of the patch or the solid: the plane's error grows with that lever arm, and a large gridded patch far from the origin (a UTM terrain top) has
        // an outer distance above 64 ulp and takes the general path, which is slow there but correct.
        // The cap 1e-2 d: Compute accepts Distance down to 1024 ulp, where 64 ulp would be 6 % d, as large as the 5 % of d the rounding repair may move vertices.
        internal const double ConvexInsetToleranceFactor = 1e-6;
        internal const double ConvexInsetUlpMultiplier = 64;
        internal const double ConvexInsetMaxToleranceFactor = 1e-2;
        // vertices of the clipped polytope this close (1e-3 d) are one vertex: the points where n nearly concurrent planes meet scatter by the input's noise, up to 4e-8 of an extent
        internal const double ConvexInsetWeldFactor = 1e-3;
        // an inset is called empty only if it is empty with the planes moved by this much less, 1e-3 d or tau if that is larger (the vertices of the clipped polytope are only
        // as exact as the input's planes are concurrent); between empty and not, the general path decides
        internal const double ConvexInsetEmptyMarginFactor = 1e-3;
        // (#2040) The patch-level cell-graph classification of the exact boolean (ExactMeshBoolean: one exact anchor ray per connected component of the cell graph instead of one
        // winding ray per patch) is on from 2 meshes here (its own default is 3, chosen only so that binary booleans stay untouched at no cost, docs/internal/design/EXACT_MESH_PARTITION.md 2.2:
        // its results are the per-patch classification's bit for bit, 2.2 "bit-identity contract", and its tests run it on two meshes). The offset's boolean always has two meshes (the
        // input and the union of the polyhedra) and tens of thousands of patches on a smooth non-convex solid, where the per-patch rays are half of the time. The patch gate stays at the
        // boolean's own 64: below it the per-patch path is cheaper.
        internal int CellGraphMinMeshes = 2;
        internal int CellGraphMinPatches = 64;
        /// <summary> (tests) set after <see cref="Compute"/>: the exact boolean classified with the cell graph (<see cref="CellGraphMinMeshes"/>), and its number of patches. </summary>
        internal bool UsedCellGraph;
        internal int BooleanPatches;
        /// <summary> (tests) set after <see cref="Compute"/>: arrangement pieces, coplanar tests, exact opposite-triangle pairs cancelled before the boolean, and whether the Outward workMesh pre-check or non-positive-polyhedron guard fell back. </summary>
        internal long BooleanPieces;
        internal long BooleanCoplanarTests;
        internal int CancelledTrianglePairs;
        internal bool OutwardPreCheckFellBack;
        internal bool OutwardDirectPreCheckExit;
        internal bool NonPositivePolyhedronFallback;
        /// <summary> (tests) leave out the parts of the cut lines strictly inside an offset polyhedron, where many of them overlap (#2363, docs/internal/design/MITERED_COVERED_CUT_LINES.md). The
        /// result is the same without it; the pieces and the memory then grow with the third power of the number of polyhedra that overlap. The cell graph runs only without it. </summary>
        internal bool LeaveOutCoveredLines = true;
        /// <summary> (tests) close the hole over a vertex with one convex edge among nearly coplanar faces (append_flat_vertex_cells) </summary>
        internal bool FlatVertexCellsEnabled = true;
        /// <summary> of the last Compute: the cells that append_flat_vertex_cells added </summary>
        internal int FlatVertexCellCount;
        /// <summary> of the last Compute: the largest distance of a point of these cells from their vertex, in units of the distance </summary>
        internal double FlatVertexCellReach;
        /// <summary>
        /// LeaveOutCoveredLines only where many polyhedra overlap: h planes that meet pairwise in a region cut it into about h^3 pieces, so the measure is the mean of h^3 over the
        /// polyhedra. h is the largest number so that h other polyhedra meet a polyhedron (by their boxes) and meet at least h others themselves: one large face among many small ones, which
        /// do not meet each other, does not count. Below MinBoxOverlaps^3 finding the covered parts costs more than it saves (an offset by a small distance has h about 15 to 25, from
        /// the polyhedra of the edges and vertices around); 0: always
        /// </summary>
        internal int MinBoxOverlaps = 25;
        /// <summary>
        /// and only where the cut lines cross often enough (ExactMeshArrangement.CoverMinCrossings), as counted before the arrangement is built. Of the real cases that finish with every cut
        /// line, those with 29 to 48 crossings per pair are up to 2 times as fast with the covers or equal, one of two with 22 is 2 times as slow. Below the limit all lines are cut; 0:
        /// always leave out
        /// </summary>
        internal double MinCrossings = 25;
        /// <summary>
        /// A mean says nothing about one narrow bore in a large part, which can take all the memory. So the sum counts too, over the places that are really deep: h^3 of the polyhedra with
        /// h of at least 50, and the crossings in the triangles with at least 50 lines (ExactMeshArrangement.CoverMaxCrossings; arrangements that run out of 5 GB have 2e8 and more)
        /// </summary>
        internal double MaxDeepOverlaps = 1e8, MaxCrossings = 1e7;
        internal const int DeepOverlap = 50;
        /// <summary> of the last Compute: the mean of h^3 (MinBoxOverlaps), the crossings per pair (MinCrossings, where h^3 is enough), the sums of the deep places, and whether the covered parts were left out </summary>
        internal double BoxOverlapsCubed, Crossings, DeepOverlapsCubed, DeepCrossings;
        internal bool UsedCoveredLines;

        /// <summary>
        /// where the covered lines are left out, also what is nearer to the input than this part of the distance, in cells of Distance / CoreCells (up to / MinCoreCells, or none, where the pairs of triangles are few): the offset polyhedra cover it (where they leave a
        /// gap the check of the result sees it, DistanceCore.Agrees, and the boolean runs again without). 0: off
        /// </summary>
        internal double CoreFraction = DefaultCoreFraction;
        internal const double DefaultCoreFraction = 0.992, CoreCells = 8, MinCoreCells = 3;
        internal double CoreNodesPerPair = DistanceCore.NodesPerPair;
        /// <summary> of the last Compute: ExactMeshBoolean.CoreCulled and CoreFellBack </summary>
        internal int CoreCulled;
        internal bool CoreFellBack;

        // the core of the offset for the boolean (section 7a of the note), and the check of its result
        void use_core(ExactMeshBoolean booleanOp, DMesh3 workMesh, DMesh3 polyhedra, double dWork, OffsetModes surface)
        {
            DistanceCore core = null;
            booleanOp.CoverCore = (pairs) => {
                core = DistanceCore.Create(workMesh, CoreFraction * dWork, dWork / CoreCells, dWork / MinCoreCells, CoreNodesPerPair * pairs, Cancellation);
                return core == null ? null : core.Ask;
            };
            booleanOp.CoreAgrees = (result) => {
                var inInput = new Lazy<DMeshAABBTree3>(() => DistanceCore.WindingTree(workMesh));
                var inPolyhedra = new Lazy<PolyhedraWinding>(() => new PolyhedraWinding(polyhedra));
                return core.Agrees(result, surface != OffsetModes.Inward,
                    (p) => surface != OffsetModes.DoubleSided && DistanceCore.Winding(inInput.Value, p) > 0 == (surface == OffsetModes.Outward) ? surface == OffsetModes.Outward : (bool?)null,
                    (p) => inPolyhedra.Value.Contains(p) == (surface != OffsetModes.Inward), Cancellation);
            };
        }

        const int MaxOverlapPairs = 20000000;
        internal static double box_overlaps_cubed(DMesh3 polyhedra, out double deep)
        {
            deep = 0;
            var root = new int[polyhedra.MaxVertexID];
            for (int i = 0; i < root.Length; ++i) root[i] = i;
            foreach (Index3i t in polyhedra.Triangles())
                for (int k = 1; k < 3; ++k) {
                    int a = ExactMeshArrangement.find_root(root, t[0]), b = ExactMeshArrangement.find_root(root, t[k]);
                    if (a != b) root[Math.Max(a, b)] = Math.Min(a, b);
                }
            var index = new int[root.Length];
            var boxes = new List<AxisAlignedBox3d>();
            foreach (int v in polyhedra.VertexIndices()) {
                int r = ExactMeshArrangement.find_root(root, v);        // (the smallest id: seen first)
                if (r == v) {
                    index[v] = boxes.Count;
                    boxes.Add(AxisAlignedBox3d.Empty);
                }
                AxisAlignedBox3d box = boxes[index[r]];
                box.Contain(polyhedra.GetVertex(v));
                boxes[index[r]] = box;
            }
            if (boxes.Count == 0)
                return 0;
            var tree = new TriangleBoxTree(boxes);
            var hits = new List<int>();
            var start = new int[boxes.Count + 1];
            for (int i = 0; i < boxes.Count; ++i) {
                tree.Query(boxes[i], hits);     // (appends; the box itself too)
                start[i + 1] = hits.Count;
                if (hits.Count > MaxOverlapPairs)
                    return deep = double.MaxValue;     // (many overlap for certain; the list would take the memory)
            }
            double sum = 0;
            var degrees = new List<int>();
            for (int i = 0; i < boxes.Count; ++i) {
                degrees.Clear();
                for (int j = start[i]; j < start[i + 1]; ++j)
                    if (hits[j] != i)
                        degrees.Add(start[hits[j] + 1] - start[hits[j]] - 1);
                degrees.Sort();
                double h = 0;
                while (h < degrees.Count && degrees[degrees.Count - 1 - (int)h] > h) h++;
                sum += h * h * h;
                if (h >= DeepOverlap)
                    deep += h * h * h;
            }
            return sum / boxes.Count;
        }

        /// <summary> (tests) called right after the Outward workMesh pre-check Compute() (eg to inject InsideOutUndecided &gt; 0). </summary>
        internal Action<ExactMeshBoolean> OutwardPreCheckHook;

        /// <summary> (tests/tools) primitive kind tag for each input triangle entering the exact arrangement. </summary>
        internal enum OffsetPrimitiveKind : byte
        {
            WorkMesh = 0,
            Prism = 1,
            Wedge = 2,
            CornerOuter = 3,
            CornerOverlapSlab = 4,
            OctreeFiller = 5
        }

        /// <summary> (tests/tools) read-only diagnostic snapshot of primitive kinds and exact arrangement right after booleanOp.Compute(). </summary>
        internal sealed class ArrangementProvenanceSnapshot
        {
            public ExactMeshBoolean Boolean;
            public byte[] Mesh0Kinds;
            public byte[] Mesh1Kinds;
            public bool UsedSingleMeshOutward;
            public int PrismPolyCount;
            public int WedgePolyCount;
            public int CornerPolyCount;
            public int FillerPolyCount;
            public int CombinedPreCancelTris;
            public int CancelledPairs;
            public List<int> CornerTriCounts;
        }

        /// <summary> (tests/tools) optional read-only provenance observer invoked after the main exact boolean Compute(); null by default (zero overhead / no behaviour change). </summary>
        internal Action<ArrangementProvenanceSnapshot> ArrangementProvenanceHook;
        /// <summary> (tests) false: the convex fast path of <see cref="OffsetModes.Inward"/> is not taken, the general path computes every input. </summary>
        internal bool ConvexInsetEnabled = true;
        /// <summary> (tests) the most face-by-vertex tests (faces times vertices) the convexity test of the fast path makes; a larger input takes the general path. </summary>
        internal long ConvexInsetCheckBudget = 1L << 22;
        /// <summary> (tests) how far, in units of Distance, a vertex may lie on the outer side of a face for the solid still to count as convex (default <see cref="ConvexInsetToleranceFactor"/>, the floor of the tolerance). </summary>
        internal double ConvexInsetTolerance = ConvexInsetToleranceFactor;
        /// <summary> (tests) the ulp multiplier of the convexity tolerance (default <see cref="ConvexInsetUlpMultiplier"/>; 0 with ConvexInsetTolerance 0: the exact test). </summary>
        internal double ConvexInsetUlps = ConvexInsetUlpMultiplier;
        /// <summary> (tests) true: every coplanar patch gets one plane even where it bulges (the flatness test of the fast path is skipped), so that the plane check of the result is what must catch the bulge. </summary>
        internal bool ConvexInsetForcePatchPlanes;
        double convexNoiseWork;      // the ulp of the largest world coordinate in the work frame (set by Compute)
        /// <summary> (tests) set after <see cref="Compute"/>: the result came from the convex fast path. </summary>
        internal bool UsedConvexInset;
        /// <summary> (tests) set after <see cref="Compute"/>: the fast path was tried and its result failed the verification (the general path then ran). </summary>
        internal bool ConvexInsetFellBack;
        /// <summary> (tests) the number of the plane at which the clipping of the fast path reports a numerical failure (not an empty polytope); -1: never. </summary>
        internal int ConvexInsetFailClipAt = -1;
        /// <summary> (tests) called with the fast path's result before its verification; may return another mesh (eg a corrupted one) to exercise the fallback. </summary>
        internal Func<DMesh3, DMesh3> ConvexInsetResultHook;
        /// <summary> (tests) global work budget for the coplanar simplification pass (0: default linear budget max(65536, 64 * tris)). </summary>
        internal long SimplifyWorkBudget = 0;
        /// <summary> (tests) work steps performed by the coplanar simplification pass in the last <see cref="Compute"/>. </summary>
        internal long SimplifyWorkCount;
        /// <summary> (tests) vertices removed by the coplanar simplification pass in the last <see cref="Compute"/>. </summary>
        internal int SimplifyVerticesRemoved;
        /// <summary> (tests) true if the coplanar simplification candidate failed post-verification and was rolled back. </summary>
        internal bool SimplifyReverted;
        /// <summary> (tests) number of targeted lock-and-retry passes performed after a coplanar simplification candidate self-intersected. </summary>
        internal int SimplifySelfIntersectionRetries;
        /// <summary> (tests) called with the simplified candidate before verification; may return a corrupted mesh to exercise rollback. </summary>
        internal Func<DMesh3, DMesh3> SimplifyResultHook;
        /// <summary> (diagnostics) called with the boolean's result, the input and the distance (all in the work frame) just before the result distances are verified, so that a refusal by that check can be examined; the hook must not modify the meshes; null (the default): no call </summary>
        internal Action<DMesh3, DMesh3, double> VerifyHook;
        /// <summary> Diagnostic hook (#2764, default null): the patches of the input after the canonical normals and the shifted planes (<see cref="PatchPlanes"/>) are built; to find where the order of the input triangles enters. </summary>
        internal Action<PatchStageInfo> PatchStageHook;
        /// <summary> Diagnostic hook (#2764, default null): the work mesh and the combined offset pieces just before the exact boolean runs. </summary>
        internal Action<DMesh3, DMesh3> PiecesStageHook;
        internal sealed class PatchStageInfo
        {
            internal Vector3d[] Verts; internal List<Index3i> Tris; internal bool[] Valid; internal int[] PatchId; internal Vector3d[] Normal;
            internal Func<int, bool> Active; internal Func<int, double> Spread;
        }
        /// <summary> (tests) called with each attempt's simplified candidate and 0-based attempt index inside the retry loop. </summary>
        internal Func<DMesh3, int, DMesh3> SimplifyAttemptHook;

        /// <summary> Result mesh on <see cref="OffsetStatus.Success"/> (empty mesh on <see cref="OffsetStatus.Empty"/>, null on failure). </summary>
        public DMesh3 Result { get; private set; }
        /// <summary> Status of the last <see cref="Compute"/> call. </summary>
        public OffsetStatus Status { get; private set; } = OffsetStatus.InvalidInput;
        /// <summary> Diagnostic message when <see cref="Status"/> is not <see cref="OffsetStatus.Success"/>. </summary>
        public string Error { get; private set; } = "";
        /// <summary> Number of convex offset polyhedra (face prisms, edge wedges, corner polyhedra) assembled before the exact boolean. </summary>
        public int PolyhedraCount { get; private set; }
        /// <summary> Number of world-coordinate positions with duplicated vertices in <see cref="Result"/> (exact touching contacts). </summary>
        public int Contacts { get; private set; }
        /// <summary> Number of clipped corners in the last Compute() that had grown to the clipping box and were cut back by tighter edge planes. </summary>
        internal int CutBackCornerCount { get; private set; }

        /// <summary> the number of corners of the last run that stood out past the offset of the faces below them and were cut </summary>
        internal int SpikeCutCornerCount { get; private set; }

        /// <summary> test switch: false builds the corners without that cut </summary>
        internal bool SpikeCutsEnabled = true;
        /// <summary> True when <see cref="SafeRounding"/> verified the result free of rounding defects. </summary>
        public bool RoundingClean { get; private set; }

        const double MinExtent = 1.1832913578315177e-271; // 2^-900
        const double MaxExtent = 8.4527124981706439e270;  // 2^900
        const double MinNormalShift = 8.900295434028806e-308; // 2^-1020 (4 * normal min; skips subnormal/near-underflow shifts; exactness of v - mid is enforced by TwoDiff)
        const double MinRelativeDistance = 1e-12;
        const double MaxRelativeMiterDistance = 1e6;
        const double MaxMiterLimit = 1e4;
        internal const double CoplanarDotThreshold = 1.0 - 1e-10;

        /// <summary>
        /// Single plane-distinctness predicate shared across Stage 2a/2b (edge wedges), endpoint clipping,
        /// Stage 3 (legacy and C1 corners), and BisectorCaps. After <see cref="canonicalize_coplanar_normals"/>
        /// partitions coplanar faces into patches with canonical normals, two offset faces share a plane iff
        /// they belong to the same valid patch (<paramref name="patchA"/> == <paramref name="patchB"/> &gt;= 0)
        /// or carry identical normals (handling disconnected coplanar faces or unit tests without patch IDs).
        /// Because <see cref="canonicalize_coplanar_normals"/> assigns every face of a multi-triangle patch the same
        /// canonical normal bit-for-bit, this predicate normally reduces to exact normal equality (<c>==</c>); the
        /// <c>patchA &gt;= 0 &amp;&amp; patchA == patchB</c> clause covers the canonicalization fallback where a zero-length or
        /// non-finite area-weighted normal leaves differing per-triangle normals in one patch.
        /// </summary>
        internal static bool is_same_offset_plane(int patchA, Vector3d nA, int patchB, Vector3d nB)
        {
            if (patchA >= 0 && patchA == patchB)
                return true;
            return nA.x == nB.x && nA.y == nB.y && nA.z == nB.z;
        }

        /// <summary>
        /// Classifies the dihedral orientation across a non-coplanar manifold edge (pa -&gt; pb) separating
        /// triangles (pa, pb, pc0) with canonical normal n0 and (pb, pa, pc1) with canonical normal n1.
        /// Matches ExactPredicates.Orient3d(pa, pb, pc0, pc1)'s sign convention (&lt; 0: convex on +n / reflex on -n;
        /// &gt; 0: reflex on +n / convex on -n; 0: coplanar side walls).
        /// For same-hemisphere faces (n0 . n1 &gt; 0), evaluates exact -Orient3d(0, pb - pa, n0, n1) so edge
        /// classification agrees with the canonical normals that Stage 1 actually extrudes in append_prism even
        /// when canonicalize_coplanar_normals flips a near-0° dihedral across a split-patch seam.
        /// Leaves &gt;= 90° creases, exact 180° razor folds (n0 . n1 &lt; -0.5), and thin blades on exact raw
        /// Orient3d(pa, pb, pc0, pc1). Intra-patch flatOrient checks (where is_same_offset_plane is true) stay on
        /// raw Orient3d to keep the #2510 DentBox guard active.
        /// </summary>
        internal static int manifold_edge_orient(
            Vector3d pa, Vector3d pb, Vector3d pc0, Vector3d pc1, Vector3d n0, Vector3d n1)
        {
            if (n0.Dot(n1) > 0.0)
                return -ExactPredicates.Orient3d(Vector3d.Zero, pb - pa, n0, n1);
            return ExactPredicates.Orient3d(pa, pb, pc0, pc1);
        }

        bool is_cancelled()
        {
            return Cancellation.IsCancellationRequested;
        }

        internal const string RoundedOffsetAdvice = " (gs.MeshOffset is an alternative: it rounds the edges instead of mitering them)";

        OffsetStatus fail(OffsetStatus status, string error)
        {
            Result = null;
            Status = status;
            Error = error ?? "";
            // a valid request the operation cannot do: name the other offset (advice only, nothing switches to it; not for DoubleSided,
            // whose open sheets MeshOffset refuses)
            if ((status == OffsetStatus.Failed || status == OffsetStatus.BudgetExceeded) && Mode != OffsetModes.DoubleSided)
                Error += RoundedOffsetAdvice;
            return status;
        }

        /// <summary>
        /// Computes the mitered offset or thickened shell. Returns true on Success, and also on Empty (Inward only: the inset consumed the
        /// whole solid, Result is an empty mesh), so Compute() is not Status == Success here. MeshOffset differs: its Empty returns false.
        /// </summary>
        public bool Compute()
        {
            PlainUnionRuns = 0;
            SheetTipRuns = 0;
            plainUnionCanHelp = false;
            ReusedExactSolids = 0;
            bool ok;
            try {
                ok = compute_blade_runs();
                if (!ok && Status == OffsetStatus.Failed && plainUnionCanHelp && !SkipExtraRunsForTests)
                    ok = plain_union_run();
            } finally {
                keptBooleans.Clear();
            }
            // (the accepted-removal report belongs to a Success only: a refusal, an Empty result or a failure after an acceptance leaves none, #2642)
            if (!ok || Status != OffsetStatus.Success) {
                AcceptedRemovedVolume = 0;
                AcceptedRemovedComponents = 0;
            }
            SlitToSheet = ok && slit_to_sheet();
            return ok;
        }

        // #2062: with the joins at blades first; where that is refused (also for its number of pieces, the joins add some) and such a join was built, once
        // more without them, as before #2062. So every success of the runs without them stays one, and the refusal of the first runs stands where both refuse
        bool compute_blade_runs()
        {
            bladeJoinsOff = false;
            bladeJoinsUsed = false;
            RunsWithoutBladeJoins = 0;
            bool ok = compute_runs();
            if (!ok && bladeJoinsUsed && (Status == OffsetStatus.Failed || Status == OffsetStatus.BudgetExceeded)) {
                string refusal = Error;
                OffsetStatus refused = Status;
                int refusedPolyhedra = PolyhedraCount, refusedContacts = Contacts;
                long refusedPieces = BooleanPieces;
                bool refusedClean = RoundingClean;
                bladeJoinsOff = true;
                RunsWithoutBladeJoins = 1;
                try {
                    ok = compute_runs();
                } finally {
                    bladeJoinsOff = false;
                }
                if (!ok && Status != OffsetStatus.Cancelled) {
                    // (not through fail(): the text has the advice of RoundedOffsetAdvice already)
                    Result = null;
                    Status = refused;
                    Error = refusal;
                    PolyhedraCount = refusedPolyhedra;
                    Contacts = refusedContacts;
                    BooleanPieces = refusedPieces;
                    RoundingClean = refusedClean;
                }
            }
            return ok;
        }

        // true in the runs without the joins at blades (#2062)
        bool bladeJoinsOff;
        // a run of this Compute built such a join
        bool bladeJoinsUsed;
        /// <summary> 1 when Compute ran again without the joins at blades, after a refusal with them, else 0 </summary>
        internal int RunsWithoutBladeJoins;
        /// <summary> whether a run of the last Compute built a join at a blade that differs from the one before #2062 </summary>
        internal bool BladeJoinsUsed => bladeJoinsUsed;
        /// <summary> (tests) no joins at blades: the construction before #2062 </summary>
        internal bool NoBladeJoinsForTests;

        // (#3278) The last run of DoubleSided: the plain union of the polyhedra of both sides without cut tips, all of DoubleSided before #3278. It can leave a tip outside the shell, so it runs only
        // after a refusal, where it cannot make an earlier result worse:
        // - solids that touch along an edge, or at a vertex of such an edge: Inward can have a gap there, which the exact shell shows and its distance check refuses; a corner of the other side fills it
        // - a sheet that hangs on an edge of a solid: the whole part counts as open, and a tip cut can come closer to the input than the distance check allows
        // - the rounding of the exact shell, or of the sheet with cut tips, left a defect, or the final check finds one
        bool plain_union_run()
        {
            string refusal = Error;
            int polyhedra = PolyhedraCount, contacts = Contacts;
            long pieces = BooleanPieces;
            bool clean = RoundingClean;
            plainUnionRun = true;
            PlainUnionRuns = 1;
            try {
                if (compute_blade_runs() && Status == OffsetStatus.Success)
                    return true;
            } finally {
                plainUnionRun = false;
            }
            if (Status == OffsetStatus.Cancelled)
                return false;
            Result = null;
            Status = OffsetStatus.Failed;
            Error = refusal;
            PolyhedraCount = polyhedra;
            Contacts = contacts;
            BooleanPieces = pieces;
            RoundingClean = clean;
            return false;
        }

        // true in plain_union_run: DoubleSided is the plain union of the polyhedra of both sides
        bool plainUnionRun;
        // a run of Compute was refused where that run does something else: see plain_union_run
        bool plainUnionCanHelp;
        // set by compute_once: closed parts were taken as Outward minus Inward
        bool exactShells;
        // ... and two solids, or two faces of one, touch along an edge
        bool touchingSolids;
        /// <summary> (tests) neither plain_union_run nor sheet_tip_runs </summary>
        internal bool SkipExtraRunsForTests;
        /// <summary> (tests) 1 when Compute ran plain_union_run, else 0 </summary>
        internal int PlainUnionRuns;

        bool compute_runs()
        {
            // The runs of compute_runs0 are the runs of before #2978, without the rounding's conflict search; where they all refuse and a crossing, a
            // contact made by the rounding (#3194) or a degenerate triangle (#2641: the joint sample of that stage repairs it) was left, once more with it. So every result they give is unchanged
            conflictRun = false;
            ConflictRuns = 0;
            keptBooleans.Clear();
            if (compute_runs0())
                return true;
            if (!conflictRunCanHelp || Status == OffsetStatus.Cancelled || !SafeRounding || SkipConflictRun)
                return false;
            string refusal = Error;
            OffsetStatus refused = Status;
            int refusedPolyhedra = PolyhedraCount, refusedContacts = Contacts;
            bool refusedClean = RoundingClean;
            conflictRun = true;
            ConflictRuns = 1;
            acceptThinRun = false;
            ConflictRunSetupForTests?.Invoke();
            try {
                if (compute_once() && Status == OffsetStatus.Success)
                    return true;
            } finally {
                conflictRun = false;
            }
            if (Status == OffsetStatus.Cancelled)
                return false;
            // (the refusal of the runs before stands, also where this run gives an empty Inward result)
            // (not through fail(): the text has the advice of RoundedOffsetAdvice already)
            Result = null;
            Status = refused;
            Error = refusal;
            PolyhedraCount = refusedPolyhedra;
            Contacts = refusedContacts;
            RoundingClean = refusedClean;
            return false;
        }

        // true in the last run of Compute (#2978, #3194): the offset's booleans use ExactMeshBoolean.RoundingConflictSearch
        bool conflictRun;
        // a boolean of the runs before was refused with a crossing, a contact made by the rounding or a degenerate triangle left: what that run can change
        bool conflictRunCanHelp;
        // such a boolean had a crossing or a contact left, not only degenerate triangles
        bool conflictLeft;
        // the retry orders of the offset's booleans. The runs before the last one have tried them; ExactMeshBoolean makes no joint sample for degenerate triangles
        // alone where orders are asked for, so the last run leaves them out there
        int repair_orders() { return conflictRun && !conflictLeft ? 0 : RepairRetryOrders; }
        /// <summary> 1 when Compute ran its last run with the conflict search, else 0 </summary>
        internal int ConflictRuns;
        /// <summary> no such run: a caller that answers a refusal with another method keeps its results as they were </summary>
        internal bool SkipConflictRun;
        // for tests (#2978): called before that run
        internal Action ConflictRunSetupForTests;

        bool compute_runs0()
        {
            conflictRunCanHelp = false;
            conflictLeft = false;
            // #2145: the default run first; only if one of the offset's three booleans refuses with RoundingNotClean (the rounding of its
            // d-sized pieces) at d < 1e-4 of the input's diagonal, once more with the small-offset degenerate area (rounding_degenerate_area).
            // Every result the default run gives is unchanged; only those refusals change. (A refusal of the default run at the final check
            // is not a trigger: its boolean passed the same 1e-12, and the cleanup reverts a result its check rejects; none was found.)
            // The d bound changes no result: from SmallOffsetLimit on, rounding_degenerate_area is the default 1e-12, so a second run
            // would repeat the first and its refusal. It is kept because it saves that run.
            int attempts = 0;
            Func<bool> attempt = () => {
                bool ok = compute_once();
                if (ok && attempts < ForceRefusedRunsForTests) {
                    Result = null;
                    refusedForDegenerate = attempts < ForceNonRoundingRefusalFromRunForTests;
                    refusedBySlivers = !ForceNotSliversForTests;
                    attempts++;
                    Status = OffsetStatus.Failed;
                    return false;
                }
                attempts++;
                return ok;
            };
            needleRun = false;
            NeedleRuns = 0;
            NeedleEndsChanged = false;
            hasShortEdges = false;
            bool refusedOk = compute_with_fallbacks(attempt);
            if (refusedOk || Status != OffsetStatus.Failed || !SafeRounding || !hasShortEdges)
                return refusedOk;
            // #2363: sub-resolution edges fold needle slivers back onto their neighbours; their normals then make the corner
            // builder drop the corner and the result has a notch. Only a refused input runs again with those edges collapsed,
            // so every result of the runs before is unchanged; if this run refuses too, the refusal before it stands.
            string firstError = Error;
            int firstPolyhedra = PolyhedraCount, firstContacts = Contacts;
            bool firstClean = RoundingClean, firstConflict = conflictRunCanHelp, firstLeft = conflictLeft, firstSmall = smallOffsetFallback;
            needleRun = true;
            NeedleRuns = 1;
            bool collapsedOk = compute_with_fallbacks(compute_once);
            needleRun = false;
            keptBooleans.RemoveAll(k => k.NeedleRun);
            if (collapsedOk && Status == OffsetStatus.Success)
                return true;
            if (Status != OffsetStatus.Cancelled) {
                Result = null;
                Status = OffsetStatus.Failed;
                Error = firstError;
                PolyhedraCount = firstPolyhedra;
                Contacts = firstContacts;
                RoundingClean = firstClean;
                // (the run with the conflict search is on the input itself: what its own runs left decides, #2978)
                conflictRunCanHelp = firstConflict;
                conflictLeft = firstLeft;
                smallOffsetFallback = firstSmall;
            }
            return false;
        }

        // the default run and, after its refusals, the small-offset and the thin-sliver run
        bool compute_with_fallbacks(Func<bool> attempt)
        {
            smallOffsetFallback = false;
            SmallOffsetFallbackRuns = 0;
            acceptThinRun = false;
            AcceptThinRuns = 0;
            if (attempt())
                return true;
            if (Status == OffsetStatus.Cancelled || !SafeRounding || !refusedForDegenerate)
                return false;
            if (sheetTipCuts > 0 && SheetTipRuns == 0 && !SkipExtraRunsForTests) {
                if (sheet_tip_runs())
                    return true;
                if (Status == OffsetStatus.Cancelled)
                    return false;
            }
            if (offsetRatio < SmallOffsetLimit) {
                smallOffsetFallback = true;
                SmallOffsetFallbackRuns = 1;
                if (attempt())
                    return true;
                if (Status == OffsetStatus.Cancelled || !refusedForDegenerate)
                    return false;
            }
            // (only where removed solids alone blocked the rounding: the other RoundingNotClean refusals, degenerate triangles left, cost no further run)
            if (!refusedBySlivers)
                return false;
            // the last run (owner 2026-12-12, #2642): a rounding whose only blemish is removed slivers of 1e-5 d thickness at most is accepted
            // (ExactMeshBoolean.AcceptThinRemovedThickness); every result of the runs before is unchanged
            acceptThinRun = true;
            AcceptThinRuns = 1;
            string refusal = Error;
            bool accepted = attempt();
            if (accepted && Status == OffsetStatus.Empty) {
                // an empty Inward result of this run may be a result that lost its solid to a removal: not verified, so the refusal stands
                Result = null;
                Status = OffsetStatus.Failed;
                Error = refusal;
                return false;
            }
            return accepted;
        }

        // (#3278) An open sheet's tips were cut (cut_tips) and the rounding of the boolean left a defect: whether it does depends on the last bits of the cut planes, so once more with the cuts
        // a little farther out (1.003 helps at a large d, 1.1 where d is about 1/1000 of the diagonal: a finer step does not move the rounding there). If these runs refuse too, the refusal before them stands
        bool sheet_tip_runs()
        {
            string refusal = Error;
            int polyhedra = PolyhedraCount, contacts = Contacts;
            bool clean = RoundingClean, slivers = refusedBySlivers, conflict = conflictRunCanHelp, left = conflictLeft;
            try {
                foreach (double factor in SheetTipFactors) {
                    sheetTipFactor = factor;
                    SheetTipRuns++;
                    if (compute_once() && Status == OffsetStatus.Success)
                        return true;
                    if (Status == OffsetStatus.Cancelled)
                        return false;
                }
            } finally {
                sheetTipFactor = 1;
            }
            Result = null;
            Status = OffsetStatus.Failed;
            Error = refusal;
            PolyhedraCount = polyhedra;
            Contacts = contacts;
            RoundingClean = clean;
            refusedForDegenerate = true;
            refusedBySlivers = slivers;
            conflictRunCanHelp = conflict;
            conflictLeft = left;
            return false;
        }

        static readonly double[] SheetTipFactors = { 1.003, 1.1 };
        // the distance of the tip cuts of an open sheet in units of the miter they end at: 1 except in the runs of sheet_tip_runs
        double sheetTipFactor = 1;
        // set by compute_once: the number of corners of an open sheet with a tip cut inside the clipping box
        int sheetTipCuts;
        /// <summary> (tests) the number of runs with the tip cuts of an open sheet farther out, 0 if there was none </summary>
        internal int SheetTipRuns;

        // true in the run of Compute on the input with its sub-resolution edges collapsed (#2363)
        bool needleRun;
        // set by compute_once: the input has edges that the needle run can collapse without losing surface
        bool hasShortEdges;
        /// <summary> (tests) 1 when Compute ran again with sub-resolution edges collapsed, else 0 </summary>
        internal int NeedleRuns;
        /// <summary> (tests) that run kept another vertex somewhere, because the first choice flattened a triangle (#4201) </summary>
        internal bool NeedleEndsChanged;
        /// <summary> the longest edge that the needle run collapses, as a fraction of the input's diagonal and of d </summary>
        internal const double NeedleEdgeDiagFraction = 1e-7;
        internal const double NeedleEdgeDistanceFraction = 1e-3;

        /// <summary>
        /// The triangles with every edge of length at most tol collapsed: each vertex moves to the first vertex (in index
        /// order) of its short edges that is itself not moved, and triangles with a repeated vertex are dropped, so a closed
        /// input stays closed. Null when no edge is that short, or when the collapse would lose surface: each dropped triangle
        /// must end on an edge (or a vertex) of a kept one and no two kept ones may be the same triangle. Then every point of the input is
        /// within tol of the collapsed surface and the reverse, and no thin part (a needle-like spike, strut or shell) vanishes.
        /// Of three close vertices in a row one pass merges two, and the edge between them and the third can be just as short (#4201), so the passes go on until no short edge is left. If that
        /// would lose surface, or move a vertex by more than tol from where the input has it, the first pass stands. target: the vertices that moved, and where to.
        /// </summary>
        internal static List<Index3i> collapse_short_edges(Vector3d[] verts, List<Index3i> tris, double tol, out Dictionary<int, int> target)
        {
            List<Index3i> first = collapse_short_edges_once(verts, tris, tol, out target);
            if (first == null) return null;
            var movedTo = new Dictionary<int, int>(target);
            for (List<Index3i> current = first; ;) {
                List<Index3i> next = collapse_short_edges_once(verts, current, tol, out Dictionary<int, int> step);
                if (step.Count == 0) {      // no short edge is left
                    target = movedTo;
                    return current;
                }
                if (next == null) return first;
                foreach (int v in new List<int>(movedTo.Keys)) {
                    if (!step.TryGetValue(movedTo[v], out int w)) continue;
                    if (!((verts[v] - verts[w]).LengthSquared <= tol * tol)) return first;
                    movedTo[v] = w;
                }
                foreach (var kv in step) movedTo[kv.Key] = kv.Value;
                current = next;
            }
        }

        // one pass of collapse_short_edges
        static List<Index3i> collapse_short_edges_once(Vector3d[] verts, List<Index3i> tris, double tol, out Dictionary<int, int> target)
        {
            target = new Dictionary<int, int>();
            double tolSq = tol * tol;
            var shortNbrs = new SortedDictionary<int, List<int>>();
            void add(int a, int b)
            {
                if (a == b || !((verts[a] - verts[b]).LengthSquared <= tolSq)) return;
                if (a > b) { int s = a; a = b; b = s; }
                if (!shortNbrs.TryGetValue(b, out var l)) shortNbrs[b] = l = new List<int>(2);
                l.Add(a);
            }
            foreach (Index3i f in tris) { add(f.a, f.b); add(f.b, f.c); add(f.c, f.a); }
            if (shortNbrs.Count == 0) return null;
            Dictionary<int, int> moved = target;    // (a local function cannot use an out parameter)
            foreach (var kv in shortNbrs) {
                int best = int.MaxValue;
                foreach (int a in kv.Value)
                    if (a < best && !target.ContainsKey(a)) best = a;
                if (best != int.MaxValue) target[kv.Key] = best;
            }
            int map(int v) => moved.TryGetValue(v, out int w) ? w : v;
            var result = new List<Index3i>(tris.Count);
            foreach (Index3i f in tris) {
                var g = new Index3i(map(f.a), map(f.b), map(f.c));
                if (g.a != g.b && g.b != g.c && g.c != g.a) result.Add(g);
            }
            var keptVerts = new HashSet<int>();
            var keptEdges = new HashSet<(int, int)>();
            var keptFaces = new HashSet<(int, int, int)>();
            (int, int) edge(int a, int b) => a < b ? (a, b) : (b, a);
            foreach (Index3i g in result) {
                int lo = Math.Min(g.a, Math.Min(g.b, g.c)), hi = Math.Max(g.a, Math.Max(g.b, g.c));
                if (!keptFaces.Add((lo, g.a ^ g.b ^ g.c ^ lo ^ hi, hi))) return null;
                keptVerts.Add(g.a); keptVerts.Add(g.b); keptVerts.Add(g.c);
                keptEdges.Add(edge(g.a, g.b)); keptEdges.Add(edge(g.b, g.c)); keptEdges.Add(edge(g.c, g.a));
            }
            foreach (Index3i f in tris) {
                int a = map(f.a), b = map(f.b), c = map(f.c);
                if (a != b && b != c && c != a) continue;
                int other = b != a ? b : c;
                if (other == a ? !keptVerts.Contains(a) : !keptEdges.Contains(edge(a, other))) return null;
            }
            return result;
        }

        /// <summary>
        /// The result of collapse_short_edges with another vertex kept where the kept one flattens a triangle (#4201). A long triangle whose height is one of the short edges
        /// loses its area when its end moves to the point on the line of the other two, and then the offset refuses the input; the other end of the short edge leaves its height. A group
        /// of merged vertices keeps the first of them (in index order, the one of collapse_short_edges before all) that leaves an area (hasArea) to every triangle at the group and has
        /// the whole group within tol. Where there is none, and where the first choice flattens nothing, nothing changes.
        /// </summary>
        internal static List<Index3i> keep_ends_that_leave_an_area(Vector3d[] verts, List<Index3i> collapsed, Dictionary<int, int> target, double tol, Func<Vector3d, Vector3d, Vector3d, bool> hasArea)
        {
            var groups = new SortedDictionary<int, List<int>>();
            foreach (var kv in target) {
                if (!groups.TryGetValue(kv.Value, out var l)) groups[kv.Value] = l = new List<int>(2);
                l.Add(kv.Key);
            }
            var at = new Dictionary<int, List<int>>();      // the triangles at each group
            for (int t = 0; t < collapsed.Count; ++t) {
                Index3i f = collapsed[t];
                for (int j = 0; j < 3; ++j) {
                    if (!groups.ContainsKey(f[j])) continue;
                    if (!at.TryGetValue(f[j], out var l)) at[f[j]] = l = new List<int>(8);
                    l.Add(t);
                }
            }
            var kept = new Dictionary<int, int>();
            int now(int v) => kept.TryGetValue(v, out int w) ? w : v;
            bool all_have_area(List<int> ts)
            {
                foreach (int t in ts)
                    if (!hasArea(verts[now(collapsed[t].a)], verts[now(collapsed[t].b)], verts[now(collapsed[t].c)])) return false;
                return true;
            }
            foreach (var group in groups) {
                int first = group.Key;
                if (!at.TryGetValue(first, out var ts) || all_have_area(ts)) continue;
                group.Value.Sort();
                bool found = false;
                foreach (int other in group.Value) {
                    if (!group.Value.TrueForAll(v => (verts[v] - verts[other]).LengthSquared <= tol * tol)) continue;
                    kept[first] = other;
                    if (found = all_have_area(ts)) break;
                }
                if (!found) kept.Remove(first);
            }
            if (kept.Count == 0) return collapsed;
            return collapsed.ConvertAll(f => new Index3i(now(f.a), now(f.b), now(f.c)));
        }

        // true in the last run of Compute (#2642): the offset's booleans accept removed slivers up to AcceptThinFraction of d
        bool acceptThinRun;
        /// <summary>
        /// the summed volume of the slivers that the rounding removed and the last run of Compute accepted, 0 when it accepted none; a
        /// result with a value here is a Success whose rounding is clean but whose solid lost these thin components (each at most
        /// 1e-5 of the offset distance thick). In the units of the input; 0 unless Status is Success and the last run accepted something
        /// </summary>
        public double AcceptedRemovedVolume;
        /// <summary> the number of components behind AcceptedRemovedVolume </summary>
        public int AcceptedRemovedComponents;
        /// <summary> the thickness of the slivers that the rounding may remove, as a fraction of d, in the last run of Compute </summary>
        internal const double AcceptThinFraction = 1e-5;
        /// <summary> 1 when Compute ran its last run with the sliver acceptance, else 0 </summary>
        internal int AcceptThinRuns;
        /// <summary> (tests) the first this many successful runs of Compute count as refused for RoundingNotClean, so that the later runs are reached </summary>
        internal int ForceRefusedRunsForTests;
        /// <summary> (tests) from this run on (0 = the first) the forced refusals are not RoundingNotClean ones, so that no further run follows </summary>
        internal int ForceNonRoundingRefusalFromRunForTests = int.MaxValue;
        /// <summary> (tests) the forced refusals are not ones by removed solids alone, so that no last run follows </summary>
        internal bool ForceNotSliversForTests;
        /// <summary> (tests) a mesh in the work frame that Compute adds to the polyhedra of the booleans, eg a thin solid that the rounding removes </summary>
        internal DMesh3 ExtraComponentForTests;
        /// <summary> (tests) called with the mesh of all offset polyhedra before they are joined and 0, or, where the two surfaces of a shell are computed apart, with those outside and 1 and those inside and -1; may change it </summary>
        internal Action<DMesh3, int> PolyhedraHook;
        /// <summary> (tests) the thickness bounds that the booleans of Compute were given, in order, or null </summary>
        internal List<double> AcceptThinSeenForTests;
        /// <summary>
        /// whether a refused boolean was refused by removed solids alone that the last run's bound would accept: a RoundingNotClean
        /// refusal whose rounding has nothing else left (MeshRoundingRepair.OnlyThinRemovedBlocks); the last run follows only then
        /// </summary>
        internal static bool RefusedBySlivers(ExactMeshBoolean op, double bound)
            => op.Status == ExactMeshBoolean.BooleanStatus.RoundingNotClean && op.Rounding != null && op.Rounding.OnlyThinRemovedBlocks(bound, out _);
        double accept_thin_bound(double dWork)
        {
            double b = acceptThinRun && SafeRounding ? AcceptThinFraction * dWork : 0;
            AcceptThinSeenForTests?.Add(b);
            return b;
        }

        // true in the second run of Compute (#2145): the offset's booleans use rounding_degenerate_area instead of 1e-12
        bool smallOffsetFallback;
        // set when an offset boolean refused with RoundingNotClean: the refusal that the small-offset run can change
        bool refusedForDegenerate;
        // set with it when the rounding of that boolean was blocked by removed solids alone (ExactMeshBoolean.AcceptThinRemovedThickness could take them at some thickness)
        bool refusedBySlivers;
        /// <summary> 1 when Compute ran the small-offset fallback, else 0. </summary>
        internal int SmallOffsetFallbackRuns;
        /// <summary> The fallback applies below this d / diagonal: from it on, rounding_degenerate_area is the default 1e-12 anyway. </summary>
        internal const double SmallOffsetLimit = 1e-4;

        bool compute_once()
        {
            release_kept_arrangements();
            refusedForDegenerate = false;
            refusedBySlivers = false;
            sheetTipCuts = 0;
            touchingSolids = false;
            exactShells = false;
            AcceptedRemovedVolume = 0;
            AcceptedRemovedComponents = 0;
            Result = null;
            Status = OffsetStatus.Failed;
            Error = "";
            PolyhedraCount = 0;
            Contacts = 0;
            RoundingClean = false;
            offsetRatio = double.NaN;
            UsedConvexInset = false;
            UsedCellGraph = false;
            UsedCoveredLines = false;
            CoreCulled = 0;
            CoreFellBack = false;
            BoxOverlapsCubed = Crossings = DeepOverlapsCubed = DeepCrossings = 0;
            BooleanPatches = 0;
            BooleanPieces = 0;
            BooleanCoplanarTests = 0;
            CancelledTrianglePairs = 0;
            OutwardPreCheckFellBack = false;
            OutwardDirectPreCheckExit = false;
            NonPositivePolyhedronFallback = false;
            ConvexInsetFellBack = false;
            SimplifyWorkCount = 0;
            SimplifyVerticesRemoved = 0;
            SimplifyReverted = false;
            SimplifySelfIntersectionRetries = 0;
            BisectorCapVertexCount = 0;
            BisectorNonPositiveCells = 0;
            BisectorBorderPrismCount = 0;
            BisectorBorderWedgeCount = 0;
            ConvexC1CornerCount = 0;
            CutBackCornerCount = 0;
            SpikeCutCornerCount = 0;
            FlatVertexCellCount = 0;
            FlatVertexCellReach = 0;
            ConvexC1FallbackCount = 0;
            OctreeDroppedPrisms = 0;
            OctreeDroppedWedges = 0;
            OctreeDroppedCorners = 0;
            OctreeFillerBoxes = 0;
            OctreeProvedInwardEmpty = false;
            OctreeNodesVisited = 0;
            OctreeEmptyProbes = 0;
            OctreeHitNodeCap = false;
            OctreeHitEmptyProbeCap = false;
            OctreeSkippedNoBuriedCandidate = false;
            OctreeFellBackNoBenefit = false;
            OctreeFellBackThinRim = false;

            if (is_cancelled()) {
                fail(OffsetStatus.Cancelled, "cancelled");
                return false;
            }
            if (Mode != OffsetModes.Outward && Mode != OffsetModes.Inward && Mode != OffsetModes.DoubleSided) {
                fail(OffsetStatus.InvalidParameters, "Mode is not a defined OffsetModes value");
                return false;
            }
            if (Mesh == null || Mesh.TriangleCount == 0) {
                fail(OffsetStatus.InvalidInput, "mesh is null or empty");
                return false;
            }
            if (!MathUtil.IsFinite(Distance) || !(Distance > 0)) {
                fail(OffsetStatus.InvalidParameters, "Distance must be finite and positive");
                return false;
            }
            if (!MathUtil.IsFinite(MiterLimit) || !(MiterLimit >= 1.0) || MiterLimit > MaxMiterLimit) {
                fail(OffsetStatus.InvalidParameters, "MiterLimit must be finite and in [1, 1e4]");
                return false;
            }
            if (MaxPieces < 0) {
                fail(OffsetStatus.InvalidParameters, "MaxPieces must not be negative");
                return false;
            }

            // Collect non-degenerate triangles welded by exact position (so unwelded STL soups work identically).
            // Skip coincident-vertex triangles BEFORE updating box so stray degenerate points cannot inflate extent.
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            var posToIdx = new Dictionary<Vector3d, int>();
            var vertsOrig = new List<Vector3d>();
            var tris = new List<Index3i>(Mesh.TriangleCount);
            foreach (int tid in Mesh.TriangleIndices()) {
                Index3i t = Mesh.GetTriangle(tid);
                Vector3d a = Mesh.GetVertex(t.a), b = Mesh.GetVertex(t.b), c = Mesh.GetVertex(t.c);
                if (!a.IsFinite || !b.IsFinite || !c.IsFinite) {
                    fail(OffsetStatus.InvalidInput, "mesh contains non-finite vertex coordinates");
                    return false;
                }
                if (a == b || b == c || c == a)
                    continue;
                int ia = map_vert_pos(a, posToIdx, vertsOrig, ref box);
                int ib = map_vert_pos(b, posToIdx, vertsOrig, ref box);
                int ic = map_vert_pos(c, posToIdx, vertsOrig, ref box);
                tris.Add(new Index3i(ia, ib, ic));
            }
            if (tris.Count == 0) {
                fail(OffsetStatus.InvalidInput, "mesh has no non-degenerate triangles");
                return false;
            }

            double extent = Math.Max(box.Width, Math.Max(box.Height, box.Depth));
            if (!MathUtil.IsFinite(extent) || extent < MinExtent || extent > MaxExtent) {
                fail(OffsetStatus.InvalidInput, "mesh extent is zero or outside supported range [2^-900, 2^900]");
                return false;
            }

            // Reject offsets below floating-point resolution at world coordinates (e.g. sub-ulp Distance at UTM origin)
            // so unscaling can never silently quantize the offset back to zero.
            double maxCoord = max_abs_coord(box);
            if (maxCoord > 0 && MathUtil.IsFinite(maxCoord)) {
                double minWorldOffset = ExactPoint3.ScaleB(1.0, pow2_exp(maxCoord) - 42); // 1024 * ulp(maxCoord)
                if (Distance < minWorldOffset) {
                    fail(OffsetStatus.InvalidParameters, "Distance is below floating-point resolution at mesh world coordinates");
                    return false;
                }
            }

            // Normalize by a power of two and a per-axis exact origin (#2214): shift axis c by box midpoint iff
            // fl(v[c] - mid) == v[c] - mid is IEEE-754 exact (zero rounding error via Knuth's TwoDiff) for every
            // input vertex; otherwise shift by 0. Subsumes Sterbenz's Lemma (always centered at UTM, |workVerts| < 4),
            // keeps exact dyadic centerings bit-identical, and prevents rounding-induced input folds.
            int scaleExp = pow2_exp(extent);
            convexNoiseWork = maxCoord > 0 && MathUtil.IsFinite(maxCoord) ? ExactPoint3.ScaleB(ExactPoint3.ScaleB(1.0, pow2_exp(maxCoord) - 52), -scaleExp) : 0;     // ulp(maxCoord) in the work frame
            Vector3d origin = new Vector3d(
                ExactOriginAxis(vertsOrig, 0, box.Min.x, box.Max.x),
                ExactOriginAxis(vertsOrig, 1, box.Min.y, box.Max.y),
                ExactOriginAxis(vertsOrig, 2, box.Min.z, box.Max.z));
            if (!origin.IsFinite) {
                fail(OffsetStatus.InvalidInput, "mesh center is not finite");
                return false;
            }
            double dWork = ExactPoint3.ScaleB(Distance, -scaleExp);
            if (!MathUtil.IsFinite(dWork) || !(dWork >= MinRelativeDistance) || dWork * MiterLimit > MaxRelativeMiterDistance) {
                fail(OffsetStatus.InvalidParameters, "Distance is outside supported working scale relative to mesh extent");
                return false;
            }

            int nv = vertsOrig.Count;
            var workVerts = new Vector3d[nv];
            for (int i = 0; i < nv; ++i)
                workVerts[i] = scale_vec(vertsOrig[i] - origin, -scaleExp);

            if (CanonicalInputOrderEnabled && ArrangementProvenanceHook == null)
                canonicalize_input_order(ref workVerts, ref tris);
            var workBox = new AxisAlignedBox3d(workVerts[0]);
            foreach (Vector3d p in workVerts) workBox.Contain(p);
            double shortEdge = Math.Min(NeedleEdgeDiagFraction * workBox.DiagonalLength, NeedleEdgeDistanceFraction * dWork);
            var collapsed = collapse_short_edges(workVerts, tris, shortEdge, out Dictionary<int, int> target);
            hasShortEdges = collapsed != null;
            if (needleRun && collapsed != null) {
                bool doPos = Mode != OffsetModes.Inward, doNeg = Mode != OffsetModes.Outward;
                tris = keep_ends_that_leave_an_area(workVerts, collapsed, target, shortEdge, (a, b, c) => offset_face_normal(a, b, c, dWork, doPos, doNeg, out _));
                NeedleEndsChanged = !ReferenceEquals(tris, collapsed);
            }
            if (!compute_in_work_frame(workVerts, tris, dWork, resolvedSelfOverlap: false,
                out DMesh3 res, out bool booleanRoundingClean, out DMesh3 refWorkMesh, out List<(Vector3d a, Vector3d b)> refBoundaryEdges))
                return false;
            AcceptedRemovedVolume = ExactPoint3.ScaleB(AcceptedRemovedVolume, 3 * scaleExp);      // (the work frame's volume, in the units of the input)

            if (res == null || res.TriangleCount == 0) {
                if (Mode == OffsetModes.Inward) {
                    Result = DMesh3.WithoutNormals();
                    Status = OffsetStatus.Empty;
                    RoundingClean = SafeRounding && booleanRoundingClean;
                    return true;
                }
                fail(OffsetStatus.Failed, "exact boolean returned an empty mesh");
                return false;
            }

            // 5. Cleanliness verification & unscaling.
            //    - When origin == 0, unscaling is an exact power-of-two ScaleB: verify in normalized coordinates so
            //      extreme scales in [2^-900, 2^900] never underflow/overflow volume/area inside NotCleanReason.
            //    - When origin != 0 (e.g. UTM), record exact pre-unscale point IDs so newly snapped UTM false contacts
            //      are caught and repaired with SharedPositionsTouch = true and strict tolerances.
            if (origin == Vector3d.Zero) {
                if (SafeRounding) {
                    string reason = MeshRobustRepair.NotCleanReason(res, checkSelfIntersections: true);
                    bool pureContacts = is_pure_contacts_only(res, reason);
                    if (reason != "" && !pureContacts) {
                        plainUnionCanHelp |= exactShells || sheetTipCuts > 0;
                        fail(OffsetStatus.Failed, "output failed cleanliness verification: " + with_small_offset_cause(reason));
                        return false;
                    }
                    Contacts = count_contacts(res);
                    RoundingClean = booleanRoundingClean && (reason == "" || pureContacts);
                } else {
                    Contacts = count_contacts(res);
                    RoundingClean = false;
                }
                if (!unscale_mesh(res, origin, scaleExp)) {
                    fail(OffsetStatus.Failed, "unscaled coordinates overflowed double range");
                    return false;
                }
            } else {
                Dictionary<int, int> prePointIds = null;
                if (SafeRounding)
                    prePointIds = build_point_ids(res);

                if (!unscale_mesh(res, origin, scaleExp)) {
                    fail(OffsetStatus.Failed, "unscaled coordinates overflowed double range");
                    return false;
                }

                if (SafeRounding) {
                    // When world coordinates exceed [2^-100, 2^100], check cleanliness on an exponent-shifted copy
                    // so clean meshes are never mutated in-place (avoiding subnormal underflow on near-zero orthogonal axes).
                    int checkShift = extreme_world_shift(res);
                    DMesh3 checkMesh = checkShift != 0 ? new DMesh3(res) : res;
                    if (checkShift != 0 && !scale_mesh_inplace(checkMesh, -checkShift)) {
                        fail(OffsetStatus.Failed, "world-coordinate cleanliness check shift overflowed double range");
                        return false;
                    }

                    bool hasNewFalseContact = has_new_false_contact(res, prePointIds);
                    string reason = MeshRobustRepair.NotCleanReason(checkMesh, checkSelfIntersections: true);
                    bool pureContacts = !hasNewFalseContact && is_pure_contacts_only(checkMesh, reason);
                    bool worldRepairOk = true;
                    bool didWorldRepair = false;

                    if (hasNewFalseContact || (reason != "" && !pureContacts)) {
                        if (is_cancelled()) {
                            fail(OffsetStatus.Cancelled, "cancelled before world-coordinate rounding repair");
                            return false;
                        }
                        double dCheck = checkShift != 0 ? ExactPoint3.ScaleB(Distance, -checkShift) : Distance;
                        double checkDiag = safe_diag(checkMesh.CachedBounds);
                        double worldMaxDisp = Math.Min(1e-5, 0.05 * dCheck / Math.Max(1e-300, checkDiag));
                        var repair = new MeshRoundingRepair(checkMesh) {
                            SharedPositionsTouch = true,
                            UlpFactor = 0,
                            AbsoluteTolerance = 0,
                            MaxDisplacement = worldMaxDisp,
                            PointIdF = vid => prePointIds.TryGetValue(vid, out int pid) ? pid : -1
                        };
                        worldRepairOk = repair.Apply();
                        didWorldRepair = true;
                        if (is_cancelled()) {
                            fail(OffsetStatus.Cancelled, "cancelled during world-coordinate rounding repair");
                            return false;
                        }
                        reason = checkMesh.TriangleCount > 0 ? MeshRobustRepair.NotCleanReason(checkMesh, checkSelfIntersections: true) : "";
                        pureContacts = is_pure_contacts_only(checkMesh, reason);
                    }

                    if (didWorldRepair && checkShift != 0) {
                        if (!scale_mesh_inplace(checkMesh, checkShift)) {
                            fail(OffsetStatus.Failed, "world-coordinate rounding repair overflowed double range");
                            return false;
                        }
                        res = checkMesh;
                    }

                    if (res.TriangleCount == 0) {
                        if (Mode == OffsetModes.Inward && worldRepairOk) {
                            Result = DMesh3.WithoutNormals();
                            Status = OffsetStatus.Empty;
                            RoundingClean = booleanRoundingClean;       // (as the other Empty path; it was true whatever the boolean's rounding, #1786)
                            return true;
                        }
                        fail(OffsetStatus.Failed, "rounding repair left an empty mesh");
                        return false;
                    }
                    if (!worldRepairOk || (reason != "" && !pureContacts)) {
                        plainUnionCanHelp |= exactShells || sheetTipCuts > 0;
                        fail(OffsetStatus.Failed, "output failed world-coordinate cleanliness verification: " + (reason != "" ? with_small_offset_cause(reason) : "rounding repair left defects"));
                        return false;
                    }
                    if (didWorldRepair) {
                        // Re-verify vertex distances in normalized work frame after world-coordinate repair moved vertices.
                        DMesh3 resWork = new DMesh3(res);
                        foreach (int vid in resWork.VertexIndices())
                            resWork.SetVertex(vid, scale_vec(resWork.GetVertex(vid) - origin, -scaleExp));
                        if (!verify_result_distances(resWork, refWorkMesh, refBoundaryEdges, dWork))
                            return false;
                    }
                    Contacts = count_contacts(res);
                    RoundingClean = booleanRoundingClean && worldRepairOk && (reason == "" || pureContacts);
                } else {
                    Contacts = count_contacts(res);
                    RoundingClean = false;
                }
            }

            Result = res;
            Status = OffsetStatus.Success;
            return true;
        }

        /// <summary> Default on: the work mesh is renumbered by coordinates (vertices by their coordinates, each triangle rotated to start at its lowest vertex, triangles sorted) before anything is built, so that the result does not depend on the order of the input vertices and triangles or on the rotation of a triangle's vertex list. <c>false</c> keeps the caller's order (the results of earlier versions, which can succeed or refuse with the order). Not combined with face provenance. </summary>
        public bool CanonicalInputOrderEnabled = true;
    }
}
