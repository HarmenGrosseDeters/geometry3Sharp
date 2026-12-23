// Copyright (c) geometry3Sharp contributors. Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1.0.txt
using System;
using System.Collections.Generic;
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
    ///     and sharp mitered convex and concave creases. For closed solids that neither overlap nor touch along an edge it is the outward offset minus the inward one (#3278).
    ///
    /// Input vertices are welded by exact position so unwelded soups (e.g. STL) are handled identically to welded meshes.
    /// Closed inputs with overlapping or nested same-orientation shells (winding &gt;= 2) are resolved once via exact
    /// self-union before offsetting; negative-winding (inside-out) regions are refused with <see cref="OffsetStatus.InsideOut"/>.
    /// Uncancelled degenerate/sliver triangles are refused with <see cref="OffsetStatus.InvalidInput"/> across all modes.
    /// Scale invariance: the input is processed in a power-of-two normalized frame centered per-axis on the triangle
    /// bounding box midpoint only where subtracting it is IEEE-exact for every used vertex (unshifted on other axes, #2214),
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
    /// there (#2363, #1806), so the pieces grow about with the result, the pairs of triangles still as n^2; <see cref="MaxPieces"/> refuses
    /// inputs with more pieces early with <see cref="OffsetStatus.BudgetExceeded"/>.
    /// Exception: an Inward inset of a convex solid is computed directly, in linear time, as the intersection of its face
    /// planes moved inward by Distance (see "The convex Inward inset" in the source for the proof and the tolerance): a needle cone of 32 slices
    /// takes milliseconds instead of 50 s. The result is the same solid with another triangulation (one face per plane, a fan of triangles); a
    /// non-convex needle takes the arrangement.
    /// Coplanar cleanup (#2080): when <see cref="SimplifyFlatRegions"/> is true (default), redundant vertices inside flat offset faces and along
    /// straight creases between two flat faces are removed after the exact boolean under a deterministic linear work budget, keeping boundary edges,
    /// non-manifold edges, and exact touching-contact vertices/edges locked and rolling back to the unsimplified mesh if any post-check fails.
    /// Usage: set the fields, call <see cref="Compute"/>, and read <see cref="Result"/> and <see cref="Status"/>.
    /// <see cref="Compute"/> can be called repeatedly on the same instance after changing parameters.
    /// In <see cref="OffsetModes.DoubleSided"/> mode on closed meshes where smooth interior regions qualify,
    /// shared-wall bisector-cap cells (#2299, #2464) with bit-exact wall cancellation replace overlapping prisms,
    /// wedges, and corners before the boolean; open sheets and low-yield meshes stay on the standard path.
    /// </summary>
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
        /// With <see cref="SafeRounding"/>, small distances also have a lower limit that depends on the part (#2145).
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
        /// </summary>
        public double MiterLimit = 4.0;
        /// <summary> Strict safe rounding and world-coordinate cleanliness verification (default true). </summary>
        public bool SafeRounding = true;
        /// <summary>
        /// Opt-in (default false, #2363): lets an <see cref="OffsetModes.Outward"/> offset use the certified octree drop of buried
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
        /// thousand / 640 thousand / 1.5 million pieces and 0.75 / 6 / 21 / 50 s (#1806). A budget of a few hundred thousand
        /// pieces refuses such inputs within about a second.
        /// </summary>
        public long MaxPieces = 0;
        /// <summary>
        /// When true (default), removes redundant vertices inside flat offset faces and along straight creases
        /// between flat faces after the exact boolean (#2080), preserving seams, non-manifold/contact edges,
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
        // winding ray per patch) is on from 2 meshes here (its own default is 3, chosen only so that binary booleans stay untouched at no cost, docs/design/EXACT_MESH_PARTITION.md 2.2:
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
        /// <summary> (tests) leave out the parts of the cut lines strictly inside an offset polyhedron, where many of them overlap (#2363, docs/design/MITERED_COVERED_CUT_LINES.md). The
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
        /// line, those with 29 to 48 crossings per pair are up to 2 times as fast with the covers or equal, one of two with 22 is 2 times as slow (#2363). Below the limit all lines are cut; 0:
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
        /// <summary> (tests) false: the convex fast path of <see cref="OffsetModes.Inward"/> (#1806) is not taken, the general path computes every input. </summary>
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
        /// <summary> (tests) number of targeted lock-and-retry passes performed after a coplanar simplification candidate self-intersected (#2345). </summary>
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
        /// <summary> (#2363) Number of clipped corners in the last Compute() that had grown to the clipping box and were cut back by tighter edge planes. </summary>
        internal int CutBackCornerCount { get; private set; }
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
        /// when canonicalize_coplanar_normals flips a near-0° dihedral across a split-patch seam (#2363).
        /// Leaves &gt;= 90° creases, exact 180° razor folds (n0 . n1 &lt; -0.5), and thin blades (#2062) on exact raw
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
            bool ok = compute_blade_runs();
            if (!ok && Status == OffsetStatus.Failed && plainUnionCanHelp && !SkipExtraRunsForTests)
                ok = plain_union_run();
            // (the accepted-removal report belongs to a Success only: a refusal, an Empty result or a failure after an acceptance leaves none, #2642)
            if (!ok || Status != OffsetStatus.Success) {
                AcceptedRemovedVolume = 0;
                AcceptedRemovedComponents = 0;
            }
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
        /// <summary> (#2062) 1 when Compute ran again without the joins at blades, after a refusal with them, else 0 </summary>
        internal int RunsWithoutBladeJoins;
        /// <summary> (#2062) whether a run of the last Compute built a join at a blade that differs from the one before #2062 </summary>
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
        /// <summary> (tests) 1 when Compute ran plain_union_run (#3278), else 0 </summary>
        internal int PlainUnionRuns;

        bool compute_runs()
        {
            // The runs of compute_runs0 are the runs of before #2978, without the rounding's conflict search; where they all refuse and a crossing or a
            // contact made by the rounding was left, once more with it (#3194). So every result they give is unchanged
            conflictRun = false;
            ConflictRuns = 0;
            if (compute_runs0())
                return true;
            if (!refusedByConflict || Status == OffsetStatus.Cancelled || !SafeRounding || SkipConflictRun)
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
        // a boolean of the runs before was refused with a crossing or a contact made by the rounding left: what that run can change
        bool refusedByConflict;
        /// <summary> 1 when Compute ran its last run with the conflict search (#2978), else 0 </summary>
        internal int ConflictRuns;
        /// <summary> no such run: a caller that answers a refusal with another method keeps its results as they were </summary>
        internal bool SkipConflictRun;
        // for tests (#2978): called before that run
        internal Action ConflictRunSetupForTests;

        bool compute_runs0()
        {
            refusedByConflict = false;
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
            hasShortEdges = false;
            bool refusedOk = compute_with_fallbacks(attempt);
            if (refusedOk || Status != OffsetStatus.Failed || !SafeRounding || !hasShortEdges)
                return refusedOk;
            // #2363: sub-resolution edges fold needle slivers back onto their neighbours; their normals then make the corner
            // builder drop the corner and the result has a notch. Only a refused input runs again with those edges collapsed,
            // so every result of the runs before is unchanged; if this run refuses too, the refusal before it stands.
            string firstError = Error;
            int firstPolyhedra = PolyhedraCount, firstContacts = Contacts;
            bool firstClean = RoundingClean, firstConflict = refusedByConflict, firstSmall = smallOffsetFallback;
            needleRun = true;
            NeedleRuns = 1;
            bool collapsedOk = compute_with_fallbacks(compute_once);
            needleRun = false;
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
                refusedByConflict = firstConflict;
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
            bool clean = RoundingClean, slivers = refusedBySlivers, conflict = refusedByConflict;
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
            refusedByConflict = conflict;
            return false;
        }

        static readonly double[] SheetTipFactors = { 1.003, 1.1 };
        // the distance of the tip cuts of an open sheet in units of the miter they end at: 1 except in the runs of sheet_tip_runs
        double sheetTipFactor = 1;
        // set by compute_once: the number of corners of an open sheet with a tip cut inside the clipping box
        int sheetTipCuts;
        /// <summary> (tests) the number of runs with the tip cuts of an open sheet farther out (#3278), 0 if there was none </summary>
        internal int SheetTipRuns;

        // true in the run of Compute on the input with its sub-resolution edges collapsed (#2363)
        bool needleRun;
        // set by compute_once: the input has edges that the needle run can collapse without losing surface
        bool hasShortEdges;
        /// <summary> (tests) 1 when Compute ran again with sub-resolution edges collapsed (#2363), else 0 </summary>
        internal int NeedleRuns;
        /// <summary> the longest edge that the needle run collapses, as a fraction of the input's diagonal and of d </summary>
        internal const double NeedleEdgeDiagFraction = 1e-7;
        internal const double NeedleEdgeDistanceFraction = 1e-3;

        /// <summary>
        /// The triangles with every edge of length at most tol collapsed: each vertex moves to the first vertex (in index
        /// order) of its short edges that is itself not moved, and triangles with a repeated vertex are dropped, so a closed
        /// input stays closed. Null when no edge is that short, or when the collapse would lose surface: each dropped triangle
        /// must end on an edge (or a vertex) of a kept one and no two kept ones may be the same triangle. Then every point of the input is
        /// within tol of the collapsed surface and the reverse, and no thin part (a needle-like spike, strut or shell) vanishes.
        /// </summary>
        internal static List<Index3i> collapse_short_edges(Vector3d[] verts, List<Index3i> tris, double tol)
        {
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
            var target = new Dictionary<int, int>();
            foreach (var kv in shortNbrs) {
                int best = int.MaxValue;
                foreach (int a in kv.Value)
                    if (a < best && !target.ContainsKey(a)) best = a;
                if (best != int.MaxValue) target[kv.Key] = best;
            }
            int map(int v) => target.TryGetValue(v, out int w) ? w : v;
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

        // true in the last run of Compute (#2642): the offset's booleans accept removed slivers up to AcceptThinFraction of d
        bool acceptThinRun;
        /// <summary>
        /// the summed volume of the slivers that the rounding removed and the last run of Compute accepted (#2642), 0 when it accepted none; a
        /// result with a value here is a Success whose rounding is clean but whose solid lost these thin components (each at most
        /// 1e-5 of the offset distance thick). In the units of the input; 0 unless Status is Success and the last run accepted something
        /// </summary>
        public double AcceptedRemovedVolume;
        /// <summary> the number of components behind AcceptedRemovedVolume (#2642) </summary>
        public int AcceptedRemovedComponents;
        /// <summary> the thickness of the slivers that the rounding may remove, as a fraction of d, in the last run of Compute (#2642) </summary>
        internal const double AcceptThinFraction = 1e-5;
        /// <summary> 1 when Compute ran its last run with the sliver acceptance (#2642), else 0 </summary>
        internal int AcceptThinRuns;
        /// <summary> (tests) the first this many successful runs of Compute count as refused for RoundingNotClean, so that the later runs are reached </summary>
        internal int ForceRefusedRunsForTests;
        /// <summary> (tests) from this run on (0 = the first) the forced refusals are not RoundingNotClean ones, so that no further run follows </summary>
        internal int ForceNonRoundingRefusalFromRunForTests = int.MaxValue;
        /// <summary> (tests) the forced refusals are not ones by removed solids alone, so that no last run follows </summary>
        internal bool ForceNotSliversForTests;
        /// <summary> (tests) a mesh in the work frame that Compute adds to the polyhedra of the booleans, eg a thin solid that the rounding removes (#2642) </summary>
        internal DMesh3 ExtraComponentForTests;
        /// <summary> (tests) called with the mesh of all offset polyhedra before they are joined and 0, or, where the two surfaces of a shell are computed apart, with those outside and 1 and those inside and -1; may change it </summary>
        internal Action<DMesh3, int> PolyhedraHook;
        /// <summary> (tests) the thickness bounds that the booleans of Compute were given, in order, or null </summary>
        internal List<double> AcceptThinSeenForTests;
        /// <summary>
        /// whether a refused boolean was refused by removed solids alone that the last run's bound would accept (#2642): a RoundingNotClean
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
        /// <summary> 1 when Compute ran the small-offset fallback (#2145), else 0. </summary>
        internal int SmallOffsetFallbackRuns;
        /// <summary> The fallback applies below this d / diagonal (#2145): from it on, rounding_degenerate_area is the default 1e-12 anyway. </summary>
        internal const double SmallOffsetLimit = 1e-4;

        bool compute_once()
        {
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
            var collapsed = collapse_short_edges(workVerts, tris,
                Math.Min(NeedleEdgeDiagFraction * workBox.DiagonalLength, NeedleEdgeDistanceFraction * dWork));
            hasShortEdges = collapsed != null;
            if (needleRun && collapsed != null)
                tris = collapsed;
            if (!compute_in_work_frame(workVerts, tris, dWork, resolvedSelfOverlap: false,
                out DMesh3 res, out bool booleanRoundingClean, out DMesh3 refWorkMesh, out List<(Vector3d a, Vector3d b)> refBoundaryEdges))
                return false;
            AcceptedRemovedVolume = ExactPoint3.ScaleB(AcceptedRemovedVolume, 3 * scaleExp);      // (the work frame's volume, in the units of the input)

            if (res == null || res.TriangleCount == 0) {
                if (Mode == OffsetModes.Inward) {
                    Result = new DMesh3();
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
                            Result = new DMesh3();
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

        bool compute_in_work_frame(Vector3d[] workVerts, List<Index3i> tris, double dWork, bool resolvedSelfOverlap,
            out DMesh3 res, out bool booleanRoundingClean, out DMesh3 refWorkMesh, out List<(Vector3d a, Vector3d b)> refBoundaryEdges,
            bool allowOctreeDrop = true)
        {
            res = null;
            booleanRoundingClean = false;
            refWorkMesh = null;
            refBoundaryEdges = null;
            ConvexC1CornerCount = 0;
            CutBackCornerCount = 0;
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

            int nv = workVerts.Length;
            int nt = tris.Count;
            bool doPos = Mode == OffsetModes.Outward || Mode == OffsetModes.DoubleSided;
            bool doNeg = Mode == OffsetModes.Inward || Mode == OffsetModes.DoubleSided;

            // Validate triangles against collinearity/slivers and exact prism orientation before building topology.
            // Rescale edge vectors by a power of two per triangle so tiny valid components do not underflow.
            var faceValid = new bool[nt];
            var faceNormal = new Vector3d[nt];
            int validFaces = 0;
            for (int t = 0; t < nt; ++t) {
                Index3i f = tris[t];
                Vector3d a = workVerts[f.a], b = workVerts[f.b], c = workVerts[f.c];
                Vector3d e1 = b - a, e2 = c - a, e3 = c - b;
                double maxEdgeComp = Math.Max(max_abs(e1), Math.Max(max_abs(e2), max_abs(e3)));
                if (!(maxEdgeComp > 0)) continue;
                int eExp = pow2_exp(maxEdgeComp);
                Vector3d se1 = scale_vec(e1, -eExp), se2 = scale_vec(e2, -eExp), se3 = scale_vec(e3, -eExp);
                double maxEdgeSq = Math.Max(se1.LengthSquared, Math.Max(se2.LengthSquared, se3.LengthSquared));
                Vector3d n = se1.Cross(se2);
                double len = n.Length;
                if (!MathUtil.IsFinite(len) || !(len > 1e-12 * maxEdgeSq))
                    continue;
                Vector3d unitN = n / len;
                Vector3d off = dWork * unitN;
                if (doPos && ExactPredicates.Orient3d(a, b, c, a + off) <= 0)
                    continue;
                if (doNeg && ExactPredicates.Orient3d(a - off, b - off, c - off, a) <= 0)
                    continue;
                faceNormal[t] = unitN;
                faceValid[t] = true;
                validFaces++;
            }
            if (validFaces == 0) {
                fail(OffsetStatus.InvalidInput, "all triangles are degenerate or too thin for the requested offset");
                return false;
            }

            // For DoubleSided thickening, consistently orient each edge-connected manifold sheet component over
            // valid triangles only so slivers cannot block orientation propagation across creases.
            if (Mode == OffsetModes.DoubleSided)
                orient_manifold_components_deterministically(tris, faceValid, faceNormal);

            // Build workMesh preserving ALL triangles (duplicating vertices on non-manifold edges or >32,766 valence
            // so DMesh3.AppendTriangle never silently drops triangles; ExactMeshBoolean welds by exact position).
            var workMesh = new DMesh3();
            for (int i = 0; i < nv; ++i) workMesh.AppendVertex(workVerts[i]);
            for (int i = 0; i < nt; ++i)
                append_triangle_preserve_all(workMesh, workVerts, tris[i]);

            // (#3278) DoubleSided: the closed parts of the input (edge-connected, no edge with an odd number of faces) are its solids, whatever open sheets lie beside them.
            // openPart: null if there is no open part
            bool[] openPart = null;
            DMesh3 solids = workMesh;
            List<AxisAlignedBox3d> solidBounds = null;
            if (Mode == OffsetModes.DoubleSided) {
                openPart = find_open_parts(nv, tris, faceValid, out int[] part);
                List<Index3i> solidTris = tris;
                if (openPart != null) {
                    solids = collect_solids(workVerts, tris, faceValid, openPart, part, out solidTris, out solidBounds);
                }
                // The thickening does not depend on which side is called outward: inside-out solids are turned over, so that they count as solids below
                // (an open part is turned over with them, which changes nothing for it; workMesh is only a surface for the distances then)
                if (!plainUnionRun && solids != null && anchored_signed_volume(workVerts, solidTris) < 0 && ExactMeshBoolean.IsWindingClosed(solids)) {
                    for (int i = 0; i < nt; ++i) {
                        tris[i] = new Index3i(tris[i].a, tris[i].c, tris[i].b);
                        faceNormal[i] = -faceNormal[i];
                    }
                    solids.ReverseOrientation(false);
                }
            }

            if (Mode == OffsetModes.Outward || Mode == OffsetModes.Inward) {
                if (!ExactMeshBoolean.IsWindingClosed(workMesh)) {
                    fail(OffsetStatus.NotClosed, "Outward and Inward modes require a mesh closed in the winding sense");
                    return false;
                }
                double vol = anchored_signed_volume(workVerts, tris);
                if (vol < 0) {
                    fail(OffsetStatus.InsideOut, "closed mesh has negative signed volume");
                    return false;
                }
            }

            // Build undirected edge adjacency over valid triangles (deterministic ascending triangle order).
            var edgeInc = new Dictionary<long, List<HalfEdgeInc>>(PairKeys.Comparer);
            var vertTris = new List<int>[nv];
            for (int i = 0; i < nv; ++i) vertTris[i] = new List<int>();
            for (int t = 0; t < nt; ++t) {
                if (!faceValid[t]) continue;
                Index3i f = tris[t];
                vertTris[f.a].Add(t);
                vertTris[f.b].Add(t);
                vertTris[f.c].Add(t);
                add_edge_inc(edgeInc, f.a, f.b, f.c, t);
                add_edge_inc(edgeInc, f.b, f.c, f.a, t);
                add_edge_inc(edgeInc, f.c, f.a, f.b, t);
            }

            var edgeKeys = new List<long>(edgeInc.Keys);
            edgeKeys.Sort();

            // In Outward/Inward modes, if degenerate/sliver triangles were filtered out, verify that:
            //   (a) remaining valid faces are still winding-balanced (no broken edge adjacency), AND
            //   (b) all filtered invalid faces cancel in exact opposite-winding pairs (no broken crease or closed sliver shell).
            if ((Mode == OffsetModes.Outward || Mode == OffsetModes.Inward) && validFaces < nt) {
                if (!edges_are_winding_balanced(edgeKeys, edgeInc) || has_uncancelled_invalid_faces(tris, faceValid)) {
                    fail(OffsetStatus.InvalidInput, "closed mesh contains degenerate or sliver triangles that break surface adjacency or drop a component");
                    return false;
                }
            }

            // In DoubleSided mode, refuse any uncancelled degenerate/sliver triangle (adjacent, bowtie-connected, or disjoint;
            // isolated coincident-vertex triangles were already skipped during input collection).
            if (Mode == OffsetModes.DoubleSided && validFaces < nt) {
                if (has_uncancelled_invalid_faces(tris, faceValid)) {
                    fail(OffsetStatus.InvalidInput, "open sheet contains uncancelled degenerate or sliver triangles");
                    return false;
                }
            }

            // Canonicalize face normals across coplanar consistently-oriented manifold patches so rotated flat quads
            // share bit-identical offset planes and exact diagonal walls (avoiding 1-ulp coplanar normal drift).
            var patchId = canonicalize_coplanar_normals(nt, workVerts, tris, faceValid, faceNormal, edgeKeys, edgeInc);
            // the number of faces of the patch of each face (once, O(faces); #2062)
            var patchFaces = patch_face_counts(patchId);
            // the per-plane face rule (#2363): one shifted plane per offset plane, read by prisms, wedges and corners
            // mixed vertices: a vertex with a convex and a reflex edge, or a non-manifold edge (the corner polyhedron there meets wedges and prisms of several planes)
            BladeJoins blades = bladeJoinsOff || NoBladeJoinsForTests ? null : new BladeJoins();
            var mixedVert = new bool[nv];
            {
                var hasConvex = new bool[nv];
                var hasReflex = new bool[nv];
                foreach (long key in edgeKeys) {
                    var inc = edgeInc[key];
                    var e0 = inc[0];
                    if (inc.Count != 2 || !(e0.u == inc[1].v && e0.v == inc[1].u)) { mixedVert[e0.u] = true; mixedVert[e0.v] = true; continue; }
                    var e1 = inc[1];
                    if (is_same_offset_plane(patchId[e0.tri], faceNormal[e0.tri], patchId[e1.tri], faceNormal[e1.tri])) continue;
                    // (#2062) at a blade with a patch normal the wedges and corners along the patch lie on top of each other, and planes that differ by the spread of the patch cut each other into slivers
                    if (blades != null && blade_rim_direction(workVerts[e0.u], workVerts[e0.v], workVerts[e0.opp], faceNormal[e0.tri], faceNormal[e1.tri], MiterLimit, out _)) {
                        mixedVert[e0.u] = true; mixedVert[e0.v] = true;
                        blades.Used = true;
                    }
                    int orient = manifold_edge_orient(workVerts[e0.u], workVerts[e0.v], workVerts[e0.opp], workVerts[e1.opp], faceNormal[e0.tri], faceNormal[e1.tri]);
                    // (an exactly coplanar edge between two planes, a razor fold, marks nothing: it is neither convex nor reflex, and the patches it joins are shifted only through their other vertices)
                    if (orient < 0) { hasConvex[e0.u] = true; hasConvex[e0.v] = true; }
                    else if (orient > 0) { hasReflex[e0.u] = true; hasReflex[e0.v] = true; }
                }
                for (int v = 0; v < nv; ++v) if (hasConvex[v] && hasReflex[v]) mixedVert[v] = true;
            }
            var pplanes = new PatchPlanes(nt, workVerts, tris, faceValid, faceNormal, patchId, vertTris, dWork, PerPlaneFacesEnabled, mixedVert);
            PatchStageHook?.Invoke(new PatchStageInfo { Verts = workVerts, Tris = tris, Valid = faceValid, PatchId = patchId, Normal = faceNormal, Active = pplanes.Has, Spread = pplanes.Spread });

            // #1806: the Inward inset of an exactly convex solid is a convex polytope, computed directly; the general path below would build n
            // overlapping prisms and an arrangement that grows as n^3 at a needle tip.
            if (Mode == OffsetModes.Inward && ConvexInsetEnabled && validFaces == nt
                && try_convex_inset(workVerts, tris, faceNormal, patchId, edgeKeys, edgeInc, vertTris, workMesh, dWork, out DMesh3 convexRes, out bool convexEmpty)) {
                UsedConvexInset = true;
                PolyhedraCount = nt;
                res = convexEmpty ? null : convexRes;
                booleanRoundingClean = true;
                refWorkMesh = workMesh;
                refBoundaryEdges = null;
                return true;
            }

            // Pre-build vertex umbrella links & boundary rim edges BEFORE emitting edge wedges so asymmetric convex
            // edge wedges can clip against adjacent endpoint faces (preventing protrusions on hip roofs / asymmetric vertices).
            var vertTriAdj = new Dictionary<long, List<int>>(PairKeys.Comparer);
            var vertBoundaryEdges = Mode == OffsetModes.DoubleSided ? new List<(int tri, int otherVert, int oppVert)>[nv] : null;
            var boundaryEdgeSegs = Mode == OffsetModes.DoubleSided ? new List<(Vector3d a, Vector3d b)>() : null;
            var rimEdges = boundaryEdgeSegs != null ? new List<HalfEdgeInc>() : null;     // (in the order of the sorted keys: the planes of clip_at_near_rims do not depend on the hashing)
            var nonManifoldSectors = new List<NonManifoldSector>();
            var vertHasNonManifoldEdge = new bool[nv];

            bool hasOpenOrOddEdge = false;
            foreach (long key in edgeKeys) {
                var inc = edgeInc[key];
                if ((inc.Count & 1) != 0)
                    hasOpenOrOddEdge = true;
                if (inc.Count == 1 && vertBoundaryEdges != null) {
                    var e = inc[0];
                    add_boundary_edge(vertBoundaryEdges, e.u, e.tri, e.v, e.opp);
                    add_boundary_edge(vertBoundaryEdges, e.v, e.tri, e.u, e.opp);
                    boundaryEdgeSegs.Add((workVerts[e.u], workVerts[e.v]));
                    rimEdges.Add(e);
                } else if (inc.Count == 2) {
                    var e0 = inc[0];
                    var e1 = inc[1];
                    if (e0.u == e1.v && e0.v == e1.u) {
                        link_umbrella_tris(vertTriAdj, e0.u, e0.tri, e1.tri);
                        link_umbrella_tris(vertTriAdj, e0.v, e0.tri, e1.tri);
                    } else {
                        vertHasNonManifoldEdge[e0.u] = true;
                        vertHasNonManifoldEdge[e0.v] = true;
                    }
                } else if (inc.Count > 2) {
                    vertHasNonManifoldEdge[inc[0].u] = true;
                    vertHasNonManifoldEdge[inc[0].v] = true;
                    if ((inc.Count % 2) == 0) {
                        int uRef = inc[0].u < inc[0].v ? inc[0].u : inc[0].v;
                        int vRef = inc[0].u < inc[0].v ? inc[0].v : inc[0].u;
                        collect_nonmanifold_sectors(workVerts, faceNormal, uRef, vRef, inc, vertTriAdj, nonManifoldSectors);
                    }
                }
            }

            // Partition each vertex into edge-connected umbrellas and map (v, tri) -> umbrella index.
            var vertUmbrellas = new List<List<int>>[nv];
            var vertTriToUmb = new Dictionary<long, int>(PairKeys.Comparer);
            for (int v = 0; v < nv; ++v) {
                if (vertTris[v].Count == 0) continue;
                var umbs = partition_vertex_umbrellas(v, vertTris[v], vertTriAdj);
                vertUmbrellas[v] = umbs;
                for (int ui = 0; ui < umbs.Count; ++ui) {
                    var umb = umbs[ui];
                    for (int j = 0; j < umb.Count; ++j)
                        vertTriToUmb[vt_key(v, umb[j])] = ui;
                }
            }

            // Optional shared-wall bisector-cap cells with bit-exact wall cancellation (#2299, #2464) for closed
            // DoubleSided solids: replaces overlapping face prisms + edge wedges + vertex corners inside qualifying
            // smooth regions whose internal walls cancel bit-for-bit in CancelExactOppositeTriangles.
            // Open meshes (e.g. WaveSheet) and low-yield sharp/saddle meshes are excluded so this path never regresses.
            BisectorCapData bisectorCaps = null;
            if (BisectorCapsEnabled && Mode == OffsetModes.DoubleSided && !hasOpenOrOddEdge) {
                bisectorCaps = build_bisector_caps(workVerts, tris, faceValid, faceNormal, patchId, edgeInc,
                    vertTris, vertUmbrellas, vertTriToUmb, vertBoundaryEdges, dWork, MiterLimit, doPos, doNeg);
                if (is_cancelled()) { fail(OffsetStatus.Cancelled, "cancelled"); return false; }
                if (bisectorCaps != null && bisectorCaps.InteriorCoreVertCount == 0)
                    bisectorCaps = null;
                BisectorCapVertexCount = bisectorCaps != null ? bisectorCaps.InteriorCoreVertCount : 0;
            }

            CertifiedOctree certifiedOctree = null;
            if (allowOctreeDrop && OctreeCertifiedDropEnabled && bisectorCaps == null && !hasOpenOrOddEdge
                && (Mode == OffsetModes.Inward || (Mode == OffsetModes.Outward && OutwardOctreeDrop))) {
                certifiedOctree = build_certified_octree(workMesh, dWork, isOutward: Mode == OffsetModes.Outward);
                if (is_cancelled()) { fail(OffsetStatus.Cancelled, "cancelled"); return false; }
                if (Mode == OffsetModes.Inward && certifiedOctree != null && certifiedOctree.ProvedInwardEmpty) {
                    // Verify workMesh is a valid 0/1-winding solid (never bypass InsideOut or self-overlap resolution).
                    var pre = new_input_check(workMesh);
                    bool preOk = pre.Compute();
                    if (!preOk && pre.Status == ExactMeshBoolean.BooleanStatus.Cancelled) {
                        fail(OffsetStatus.Cancelled, "cancelled during inward empty pre-check");
                        return false;
                    }
                    bool workInsideOut = (pre.InsideOutCellsOfInput != null && pre.InsideOutCellsOfInput[0] > 0) || pre.InsideOutUndecided > 0;
                    bool workOutside01 = pre.WindingOutsideZeroOneOfInput != null && pre.WindingOutsideZeroOneOfInput[0];
                    if (preOk && workInsideOut) {
                        fail(OffsetStatus.InsideOut, "closed input mesh contains an inside-out shell");
                        return false;
                    }
                    if (preOk && workOutside01) {
                        double diagIn = safe_diag(workMesh.CachedBounds);
                        double rMax = Math.Min(1e-5, 0.05 * dWork / Math.Max(1.0, diagIn));
                        return resolve_self_overlapping_work_mesh(workMesh, dWork, rMax, resolvedSelfOverlap,
                            out res, out booleanRoundingClean, out refWorkMesh, out refBoundaryEdges);
                    }
                    if (preOk) {
                        OctreeProvedInwardEmpty = true;
                        PolyhedraCount = 0;
                        res = null;
                        booleanRoundingClean = true;
                        refWorkMesh = workMesh;
                        refBoundaryEdges = null;
                        return true;
                    }
                }
            }

            var combined = new DMesh3();
            int polyCount = 0;
            bool nonPositivePolyhedron = false;
            bool trackProv = ArrangementProvenanceHook != null;
            List<byte> combinedKinds = trackProv ? new List<byte>(nt * 12) : null;
            List<int> cornerTriCounts = trackProv ? new List<int>(nv) : null;
            int prismPolyCount = 0, wedgePolyCount = 0, cornerPolyCount = 0, fillerPolyCount = 0;

            // 1. Per-triangle offset prisms (or shared-wall bisector-cap cells for core faces)
            //    with canonical per-edge diagonals so shared walls cancel bit-for-bit.
            // (#3278) DoubleSided of clean closed solids: each side keeps its own polyhedra, so that a corner tip that runs through the surface does not stand out on the other side (see the
            // boolean below). Open parts have no two sides: beside such solids their polyhedra go into a mesh of their own. Where the solids are not clean (they overlap, or the check ran out of
            // MaxPieces) everything goes into one mesh, whose plain union can keep such a tip
            bool twoSided = Mode == OffsetModes.DoubleSided && !plainUnionRun && solids != null && is_clean_solid(solids);
            exactShells = twoSided;
            if (is_cancelled()) { fail(OffsetStatus.Cancelled, "cancelled"); return false; }
            bool isOpen(int tri) => openPart != null && openPart[tri];
            bool hasTwoSides(int tri) => twoSided && !isOpen(tri);
            for (int i = 0; i < nonManifoldSectors.Count; ++i)
                touchingSolids |= hasTwoSides(nonManifoldSectors[i].triA);
            DMesh3 combinedNeg = twoSided ? new DMesh3() : combined;
            List<byte> combinedNegKinds = twoSided && trackProv ? new List<byte>() : combinedKinds;
            DMesh3 combinedOpen = twoSided && openPart != null ? new DMesh3() : combined;
            List<byte> combinedOpenKinds = combinedOpen != combined && trackProv ? new List<byte>() : combinedKinds;
            DMesh3 posMesh(int tri) => isOpen(tri) ? combinedOpen : combined;
            DMesh3 negMesh(int tri) => isOpen(tri) ? combinedOpen : combinedNeg;

            for (int t = 0; t < nt; ++t) {
                if (is_cancelled()) { fail(OffsetStatus.Cancelled, "cancelled"); return false; }
                if (!faceValid[t]) continue;
                Index3i f = tris[t];
                if (bisectorCaps != null && bisectorCaps.IsCoreFace[t]) {
                    if (doPos) {
                        if (!emit_core_bisector_face_cell(combined, t, f, workVerts, faceNormal[t],
                            bisectorCaps.PosCaps, dWork, isPos: true, ref nonPositivePolyhedron)) {
                            fail(OffsetStatus.Failed, "failed to emit outward bisector offset cell for a valid face");
                            return false;
                        }
                        polyCount++;
                    }
                    if (doNeg) {
                        if (!emit_core_bisector_face_cell(combinedNeg, t, f, workVerts, faceNormal[t],
                            bisectorCaps.NegCaps, dWork, isPos: false, ref nonPositivePolyhedron)) {
                            fail(OffsetStatus.Failed, "failed to emit inward bisector offset cell for a valid face");
                            return false;
                        }
                        polyCount++;
                    }
                    if (!(bisectorCaps.IsMixedBorderVert[f.a] || bisectorCaps.IsMixedBorderVert[f.b] || bisectorCaps.IsMixedBorderVert[f.c]))
                        continue;
                    // (the cell is cut back at a vertex where only a part of the faces has cells: its prism as well, see IsMixedBorderVert)
                    BisectorBorderPrismCount++;
                }

                Vector3d a = workVerts[f.a], b = workVerts[f.b], c = workVerts[f.c];
                Vector3d off = dWork * faceNormal[t];
                Vector3d aT = a + off, bT = b + off, cT = c + off, aB = a - off, bB = b - off, cB = c - off;
                if (pplanes.Has(patchId[t])) {
                    Vector3d n = faceNormal[t]; int pq = patchId[t];
                    aT = pplanes.Shift(a, n, pq, 1, dWork); bT = pplanes.Shift(b, n, pq, 1, dWork); cT = pplanes.Shift(c, n, pq, 1, dWork);
                    aB = pplanes.Shift(a, n, pq, -1, dWork); bB = pplanes.Shift(b, n, pq, -1, dWork); cB = pplanes.Shift(c, n, pq, -1, dWork);
                }
                if (doPos) {
                    if (certifiedOctree != null && try_drop_positive_prism_by_octree(certifiedOctree, a, b, c, aT, bT, cT, f.a, f.b, f.c, faceNormal[t])) {
                        OctreeDroppedPrisms++;
                    } else {
                        if (!append_prism(posMesh(t), a, b, c, aT, bT, cT, f.a, f.b, f.c, ref nonPositivePolyhedron)) {
                            fail(OffsetStatus.Failed, "failed to emit outward offset prism for a valid face");
                            return false;
                        }
                        polyCount++;
                    }
                }
                if (doNeg) {
                    if (certifiedOctree != null && try_drop_positive_prism_by_octree(certifiedOctree, aB, bB, cB, a, b, c, f.a, f.b, f.c, faceNormal[t])) {
                        OctreeDroppedPrisms++;
                    } else {
                        if (!append_prism(negMesh(t), aB, bB, cB, a, b, c, f.a, f.b, f.c, ref nonPositivePolyhedron)) {
                            fail(OffsetStatus.Failed, "failed to emit inward offset prism for a valid face");
                            return false;
                        }
                        polyCount++;
                    }
                }
            }
            if (trackProv) {
                prismPolyCount = polyCount;
                fill_kinds_to(combinedKinds, combined.MaxTriangleID, (byte)OffsetPrimitiveKind.Prism);
                fill_kinds_to(combinedNegKinds, combinedNeg.MaxTriangleID, (byte)OffsetPrimitiveKind.Prism);
                fill_kinds_to(combinedOpenKinds, combinedOpen.MaxTriangleID, (byte)OffsetPrimitiveKind.Prism);
            }

            var vertPosConvexEdges = doPos ? new List<ConvexEdgeInfo>[nv] : null;
            var vertNegConvexEdges = doNeg ? new List<ConvexEdgeInfo>[nv] : null;
            var vertPosHasReflex = doPos ? new bool[nv] : null;
            var vertNegHasReflex = doNeg ? new bool[nv] : null;

            // The wedges are planned in a first pass (nothing is emitted: the cap polygons and clip planes of each wedge are collected) and emitted in the second: a clip plane that
            // splits the end cap of a wedge also clips the wedges that share that cap (#2579, see WedgeClipBook)
            var wedgeBook = new WedgeClipBook { Blades = blades };
            for (int wedgePass = 0; wedgePass < 2; ++wedgePass) {
                wedgeBook.Collecting = wedgePass == 0;
                // 2a. Manifold convex edge wedges (clipped against endpoint umbrella faces if an asymmetric corner would protrude).
                foreach (long key in edgeKeys) {
                    if (is_cancelled()) { fail(OffsetStatus.Cancelled, "cancelled"); return false; }
                    var inc = edgeInc[key];
                    if (inc.Count != 2)
                        continue;
                    var e0 = inc[0];
                    var e1 = inc[1];
                    WedgeEnds endsA = null, endsB = null, endsC = null;
                    if (!(e0.u == e1.v && e0.v == e1.u))
                        continue;
                    if (is_same_offset_plane(patchId[e0.tri], faceNormal[e0.tri], patchId[e1.tri], faceNormal[e1.tri])) {
                        int flatOrient = ExactPredicates.Orient3d(
                            workVerts[e0.u], workVerts[e0.v], workVerts[e0.opp], workVerts[e1.opp]);
                        if (flatOrient > 0 && doPos) {
                            vertPosHasReflex[e0.u] = true;
                            vertPosHasReflex[e0.v] = true;
                        } else if (flatOrient < 0 && doNeg) {
                            vertNegHasReflex[e0.u] = true;
                            vertNegHasReflex[e0.v] = true;
                        }
                        continue;
                    }

                    if (bisectorCaps != null && bisectorCaps.IsCoreFace[e0.tri] && bisectorCaps.IsCoreFace[e1.tri]) {
                        if (!(bisectorCaps.IsMixedBorderVert[e0.u] || bisectorCaps.IsMixedBorderVert[e0.v]))
                            continue;       // (the cells of the two faces cover the wedge)
                        BisectorBorderWedgeCount++;
                    }

                    Vector3d pa = workVerts[e0.u], pb = workVerts[e0.v], pc0 = workVerts[e0.opp], pc1 = workVerts[e1.opp];
                    int orient = manifold_edge_orient(pa, pb, pc0, pc1, faceNormal[e0.tri], faceNormal[e1.tri]);

                    if (orient == 0) {
                        // Exact 180-degree razor fold (opposing coplanar faces sharing a crease edge).
                        if (faceNormal[e0.tri].Dot(faceNormal[e1.tri]) < -0.5) {
                            // (one wedge fills the fold for both sides, unless each side keeps its own polyhedra (#3278))
                            if (doPos && doNeg && !hasTwoSides(e0.tri)) {
                                vertNegHasReflex[e0.u] = true;
                                vertNegHasReflex[e0.v] = true;
                            }
                            if (doPos && emit_edge_wedge(posMesh(e0.tri), pa, pb, e0.u, e0.v, pc0, faceNormal[e0.tri], faceNormal[e1.tri],
                                dWork, MiterLimit, isNegSide: false, e0.tri, e1.tri, vertUmbrellas, vertTriToUmb, faceNormal,
                                out var bevelPos, out var profPos, out bool clippedPos, ref nonPositivePolyhedron, patchId, pplanes, endsA = new WedgeEnds(), book: wedgeBook)) {
                                polyCount++;
                                record_vertex_convex_edge(vertPosConvexEdges, e0.u, e0.v, e0.tri, e1.tri, bevelPos, partnerNormal: null, profPos, clippedPos, endsA);
                            }
                            if (doNeg && (!doPos || hasTwoSides(e0.tri)) && emit_edge_wedge(negMesh(e0.tri), pb, pa, e0.v, e0.u, pc0, -faceNormal[e0.tri], -faceNormal[e1.tri],
                                dWork, MiterLimit, isNegSide: true, e0.tri, e1.tri, vertUmbrellas, vertTriToUmb, faceNormal,
                                out var bevelNeg, out var profNeg, out bool clippedNeg, ref nonPositivePolyhedron, patchId, pplanes, endsB = new WedgeEnds(), book: wedgeBook)) {
                                polyCount++;
                                record_vertex_convex_edge(vertNegConvexEdges, e0.u, e0.v, e0.tri, e1.tri, bevelNeg, partnerNormal: null, profNeg, clippedNeg, endsB);
                            }
                        } else {
                            if (doPos) { vertPosHasReflex[e0.u] = true; vertPosHasReflex[e0.v] = true; }
                            if (doNeg) { vertNegHasReflex[e0.u] = true; vertNegHasReflex[e0.v] = true; }
                        }
                        continue;
                    }

                    if (orient < 0) {
                        if (doNeg) { vertNegHasReflex[e0.u] = true; vertNegHasReflex[e0.v] = true; }
                        bool droppedWedge = false;
                        if (doPos && emit_edge_wedge(posMesh(e0.tri), pa, pb, e0.u, e0.v, pc0, faceNormal[e0.tri], faceNormal[e1.tri],
                            dWork, MiterLimit, isNegSide: false, e0.tri, e1.tri, vertUmbrellas, vertTriToUmb, faceNormal,
                            out var bevelPlane, out var profileWorkOffsets, out bool wasEndpointClipped, ref nonPositivePolyhedron, patchId, pplanes, endsC = new WedgeEnds(), book: wedgeBook,
                            dropOctree: certifiedOctree, droppedByOctree: out droppedWedge)) {
                            if (droppedWedge) OctreeDroppedWedges++;
                            else polyCount++;
                            record_vertex_convex_edge(vertPosConvexEdges, e0.u, e0.v, e0.tri, e1.tri, bevelPlane, partnerNormal: null, profileWorkOffsets, wasEndpointClipped, endsC);
                        }
                    } else {
                        if (doPos) { vertPosHasReflex[e0.u] = true; vertPosHasReflex[e0.v] = true; }
                        bool droppedWedge = false;
                        if (doNeg && emit_edge_wedge(negMesh(e0.tri), pb, pa, e0.v, e0.u, pc0, -faceNormal[e0.tri], -faceNormal[e1.tri],
                            dWork, MiterLimit, isNegSide: true, e0.tri, e1.tri, vertUmbrellas, vertTriToUmb, faceNormal,
                            out var bevelPlane, out var profileWorkOffsets, out bool wasEndpointClipped, ref nonPositivePolyhedron, patchId, pplanes, endsC = new WedgeEnds(), book: wedgeBook,
                            dropOctree: certifiedOctree, droppedByOctree: out droppedWedge)) {
                            if (droppedWedge) OctreeDroppedWedges++;
                            else polyCount++;
                            record_vertex_convex_edge(vertNegConvexEdges, e0.u, e0.v, e0.tri, e1.tri, bevelPlane, partnerNormal: null, profileWorkOffsets, wasEndpointClipped, endsC);
                        }
                    }
                }

                // 2b. Non-manifold edge sectors: > pi interior on -n (Inward), > pi exterior on +n (DoubleSided), and in Outward mode the material sectors < pi, each the
                // convex edge of its own solid (#1956: the union of the offsets of the solids; no wedge across a gap between two solids).
                for (int si = 0; si < nonManifoldSectors.Count; ++si) {
                    if (is_cancelled()) { fail(OffsetStatus.Cancelled, "cancelled"); return false; }
                    var s = nonManifoldSectors[si];
                    if (is_same_offset_plane(patchId[s.triA], faceNormal[s.triA], patchId[s.triB], faceNormal[s.triB]))
                        continue;
                    if (s.ownConvex) {
                        // Outward: the offset of the input is the union of the offsets of its solids (also where solids touch along an edge): each
                        // material sector of less than pi has the miter wedge of its own two faces, as a manifold convex edge
                        if (Mode == OffsetModes.Outward && doPos
                            && emit_edge_wedge(posMesh(s.triA), workVerts[s.uRef], workVerts[s.vRef], s.uRef, s.vRef, workVerts[s.oppA],
                                faceNormal[s.triA], faceNormal[s.triB], dWork, MiterLimit, isNegSide: false, s.triA, s.triB,
                                vertUmbrellas, vertTriToUmb, faceNormal, out var ownBevel, ref nonPositivePolyhedron, patchId, pplanes, book: wedgeBook)) {
                            polyCount++;
                            record_vertex_convex_edge(vertPosConvexEdges, s.uRef, s.vRef, s.triA, s.triB, ownBevel, partnerNormal: null);
                        }
                        continue;
                    }
                    // (Outward: no wedge across the gap between two solids, that is the offset of the solids merged, not their union)
                    if (s.isExterior && doPos && Mode != OffsetModes.Outward) {
                        if (emit_edge_wedge(posMesh(s.triA), workVerts[s.uRef], workVerts[s.vRef], s.uRef, s.vRef, workVerts[s.oppA],
                            faceNormal[s.triA], faceNormal[s.triB], dWork, MiterLimit, isNegSide: false, s.triA, s.triB,
                            vertUmbrellas, vertTriToUmb, faceNormal, out var bevelPlane, ref nonPositivePolyhedron, patchId, pplanes, book: wedgeBook)) {
                            polyCount++;
                            // Record partner face normals so neither touching shell's corner overshoots the cross-shell wedge.
                            record_vertex_convex_edge(vertPosConvexEdges, s.uRef, s.vRef, s.triA, s.triB, bevelPlane,
                                partnerNormal: (faceNormal[s.triA], faceNormal[s.triB]));
                        }
                    } else if (!s.isExterior && doNeg) {
                        if (emit_edge_wedge(negMesh(s.triA), workVerts[s.vRef], workVerts[s.uRef], s.vRef, s.uRef, workVerts[s.oppA],
                            -faceNormal[s.triA], -faceNormal[s.triB], dWork, MiterLimit, isNegSide: true, s.triA, s.triB,
                            vertUmbrellas, vertTriToUmb, faceNormal, out var bevelPlane, ref nonPositivePolyhedron, patchId, pplanes, book: wedgeBook)) {
                            polyCount++;
                            record_vertex_convex_edge(vertNegConvexEdges, s.uRef, s.vRef, s.triA, s.triB, bevelPlane,
                                partnerNormal: (-faceNormal[s.triA], -faceNormal[s.triB]));
                        }
                    }
                }
                if (wedgePass == 0) {
                    wedgeBook.Propagate();
                    taperedWedges = wedgeBook.HasTapers;
                }
            }
            if (trackProv) {
                wedgePolyCount = polyCount - prismPolyCount;
                fill_kinds_to(combinedKinds, combined.MaxTriangleID, (byte)OffsetPrimitiveKind.Wedge);
                fill_kinds_to(combinedNegKinds, combinedNeg.MaxTriangleID, (byte)OffsetPrimitiveKind.Wedge);
                fill_kinds_to(combinedOpenKinds, combinedOpen.MaxTriangleID, (byte)OffsetPrimitiveKind.Wedge);
            }

            bool[] vertOnNonPlanarPatch = (ConvexC1CornersEnabled && bisectorCaps == null)
                ? compute_c1_non_planar_patch_verts(nv, workVerts, tris, faceNormal, patchId, patchFaces, convexNoiseWork)
                : null;

            int cutBackCorners = 0, tipCuts = 0;
            thinRimCornerLost = false;
            // 3. Per-(vertex, umbrella) mitered convex corner polyhedra: strictly convex interior Tier-1 vertices use
            //    C1 Voronoi-cone cells with exact W(e) end-cap matching (unsnapSlab == 0), failing closed to legacy;
            //    all other non-#2424 corners stay on emit_vertex_corner_clipped.
            // the offset of an open sheet ends flat at the rim, so near a rim it does not contain the ball around a vertex that the cells of append_flat_vertex_cells fill
            SegmentBvh rimBvh = boundaryEdgeSegs != null && boundaryEdgeSegs.Count > 0 ? new SegmentBvh(boundaryEdgeSegs) : null;
            OpenRims openRims = rimEdges != null ? new OpenRims(rimEdges, tris, nv) : null;
            bool flatVertexCellsAllowed(int v) => FlatVertexCellsEnabled && (rimBvh == null || rimBvh.MinDistanceSquared(workVerts[v]) > FlatVertexRimClearance * FlatVertexRimClearance * dWork * dWork);
            for (int v = 0; v < nv; ++v) {
                if (is_cancelled()) { fail(OffsetStatus.Cancelled, "cancelled"); return false; }
                if (bisectorCaps != null && bisectorCaps.IsInteriorCoreVert[v])
                    continue;
                var umbrellas = vertUmbrellas[v];
                if (umbrellas == null)
                    continue;

                var bndAtV = vertBoundaryEdges != null ? vertBoundaryEdges[v] : null;
                bool c1VertEligible = ConvexC1CornersEnabled && bisectorCaps == null && umbrellas.Count == 1
                    && !vertHasNonManifoldEdge[v] && (bndAtV == null || bndAtV.Count == 0)
                    && !vertOnNonPlanarPatch[v];
                for (int u = 0; u < umbrellas.Count; ++u) {
                    var umb = umbrellas[u];
                    if (umb.Count < 3)
                        continue;

                    var umbSet = new HashSet<int>(umb);
                    bool open = isOpen(umb[0]), shell = Mode == OffsetModes.DoubleSided && !hasTwoSides(umb[0]);
                    DMesh3 cornerPos = posMesh(umb[0]), cornerNeg = negMesh(umb[0]);
                    List<byte> cornerPosKinds = open ? combinedOpenKinds : combinedKinds, cornerNegKinds = open ? combinedOpenKinds : combinedNegKinds;
                    List<(Vector3d n, double rhs)> posExtraPlanes = null, negExtraPlanes = null;
                    int convexPos = doPos ? collect_umbrella_convex_edges(vertPosConvexEdges[v], umbSet, out posExtraPlanes) : 0;
                    if (convexPos == 1 && flatVertexCellsAllowed(v)) {
                        int cells = append_flat_vertex_cells(cornerPos, v, umb, workVerts, tris, faceNormal, patchId, +1.0, dWork, pplanes, vertPosConvexEdges[v], cornerTriCounts, ref FlatVertexCellReach);
                        polyCount += cells;
                        if (trackProv) fill_kinds_to(cornerPosKinds, cornerPos.MaxTriangleID, (byte)OffsetPrimitiveKind.CornerOuter);
                        FlatVertexCellCount += cells;
                    }
                    if (convexPos >= 2) {
                        int preTri = cornerPos.MaxTriangleID;
                        bool droppedCorner = false;
                        bool c1Ok = c1VertEligible && !vertPosHasReflex[v]
                            && try_emit_c1_convex_corner(cornerPos, v, umb, umbSet, workVerts, tris, faceNormal, patchId,
                                edgeInc, +1.0, vertPosConvexEdges[v], posExtraPlanes, dWork, MiterLimit, cornerPosKinds, pplanes,
                                certifiedOctree, out droppedCorner);
                        if (c1Ok) {
                            if (droppedCorner) {
                                OctreeDroppedCorners++;
                            } else {
                                ConvexC1CornerCount++;
                                polyCount++;
                                if (trackProv) cornerTriCounts.Add(cornerPos.MaxTriangleID - preTri);
                            }
                        } else if (emit_vertex_corner_clipped(cornerPos, v, umb, umbSet, workVerts, tris, faceNormal, patchId, +1.0,
                            posExtraPlanes, bndAtV, dWork, MiterLimit, ref nonPositivePolyhedron, cornerPosKinds, pplanes,
                            certifiedOctree, out droppedCorner, edgeInc, ref cutBackCorners, ref tipCuts, sheetTipFactor, shell: shell, openSheet: open && !plainUnionRun, blades: blades, bladeEdges: vertPosConvexEdges[v], rims: openRims)) {
                            if (droppedCorner) {
                                OctreeDroppedCorners++;
                            } else {
                                if (c1VertEligible && !vertPosHasReflex[v])
                                    ConvexC1FallbackCount++;
                                polyCount++;
                                if (trackProv) cornerTriCounts.Add(cornerPos.MaxTriangleID - preTri);
                            }
                        } else if (thin_rim_corner_lost(vertPosConvexEdges[v], v, umbSet, workVerts, faceNormal, patchFaces))
                            thinRimCornerLost = true;
                    }
                    int convexNeg = doNeg ? collect_umbrella_convex_edges(vertNegConvexEdges[v], umbSet, out negExtraPlanes) : 0;
                    if (convexNeg == 1 && flatVertexCellsAllowed(v)) {
                        int cells = append_flat_vertex_cells(cornerNeg, v, umb, workVerts, tris, faceNormal, patchId, -1.0, dWork, pplanes, vertNegConvexEdges[v], cornerTriCounts, ref FlatVertexCellReach);
                        polyCount += cells;
                        if (trackProv) fill_kinds_to(cornerNegKinds, cornerNeg.MaxTriangleID, (byte)OffsetPrimitiveKind.CornerOuter);
                        FlatVertexCellCount += cells;
                    }
                    if (convexNeg >= 2) {
                        int preTri = cornerNeg.MaxTriangleID;
                        bool droppedCorner = false;
                        bool c1Ok = c1VertEligible && !vertNegHasReflex[v]
                            && try_emit_c1_convex_corner(cornerNeg, v, umb, umbSet, workVerts, tris, faceNormal, patchId,
                                edgeInc, -1.0, vertNegConvexEdges[v], negExtraPlanes, dWork, MiterLimit, cornerNegKinds, pplanes,
                                certifiedOctree, out droppedCorner);
                        if (c1Ok) {
                            if (droppedCorner) {
                                OctreeDroppedCorners++;
                            } else {
                                ConvexC1CornerCount++;
                                polyCount++;
                                if (trackProv) cornerTriCounts.Add(cornerNeg.MaxTriangleID - preTri);
                            }
                        } else if (emit_vertex_corner_clipped(cornerNeg, v, umb, umbSet, workVerts, tris, faceNormal, patchId, -1.0,
                            negExtraPlanes, bndAtV, dWork, MiterLimit, ref nonPositivePolyhedron, cornerNegKinds, pplanes,
                            certifiedOctree, out droppedCorner, edgeInc, ref cutBackCorners, ref tipCuts, sheetTipFactor, shell: shell, openSheet: open && !plainUnionRun, blades: blades, bladeEdges: vertNegConvexEdges[v], rims: openRims)) {
                            if (droppedCorner) {
                                OctreeDroppedCorners++;
                            } else {
                                if (c1VertEligible && !vertNegHasReflex[v])
                                    ConvexC1FallbackCount++;
                                polyCount++;
                                if (trackProv) cornerTriCounts.Add(cornerNeg.MaxTriangleID - preTri);
                            }
                        } else if (thin_rim_corner_lost(vertNegConvexEdges[v], v, umbSet, workVerts, faceNormal, patchFaces))
                            thinRimCornerLost = true;
                    }
                }
            }
            CutBackCornerCount = cutBackCorners;
            sheetTipCuts = tipCuts;
            bladeJoinsUsed |= blades != null && blades.Used;
            if (trackProv) {
                cornerPolyCount = polyCount - prismPolyCount - wedgePolyCount;
                fill_kinds_to(combinedKinds, combined.MaxTriangleID, (byte)OffsetPrimitiveKind.CornerOuter);
                fill_kinds_to(combinedNegKinds, combinedNeg.MaxTriangleID, (byte)OffsetPrimitiveKind.CornerOuter);
                fill_kinds_to(combinedOpenKinds, combinedOpen.MaxTriangleID, (byte)OffsetPrimitiveKind.CornerOuter);
            }
            if (certifiedOctree != null && (OctreeDroppedPrisms > 0 || OctreeDroppedWedges > 0 || OctreeDroppedCorners > 0)) {
                if (thinRimCornerLost) {
                    // Never emit 0.992*d cuboid fillers over a missing thin-blade rim corner (#2062), which could
                    // hide the notch from the verification or expose a grid cuboid stub: fall back cleanly to the un-dropped path.
                    OctreeFellBackThinRim = true;
                    return compute_in_work_frame(workVerts, tris, dWork, resolvedSelfOverlap,
                        out res, out booleanRoundingClean, out refWorkMesh, out refBoundaryEdges, allowOctreeDrop: false);
                }
                int fillerBoxes = emit_used_octree_cuboids(combined, certifiedOctree);
                if (Mode == OffsetModes.Outward && (long)OctreeMinDropsPerFiller * fillerBoxes > (long)OctreeDroppedPrisms + OctreeDroppedWedges + OctreeDroppedCorners) {
                    // The fillers would cost more than the drops save: take the un-dropped path.
                    OctreeFellBackNoBenefit = true;
                    return compute_in_work_frame(workVerts, tris, dWork, resolvedSelfOverlap,
                        out res, out booleanRoundingClean, out refWorkMesh, out refBoundaryEdges, allowOctreeDrop: false);
                }
                OctreeFillerBoxes = fillerBoxes;
                fillerPolyCount = fillerBoxes;
                polyCount += fillerBoxes;
                if (trackProv)
                    fill_kinds_to(combinedKinds, combined.MaxTriangleID, (byte)OffsetPrimitiveKind.OctreeFiller);
            }

            if (combinedOpen != combined) {
                append_open_polyhedra(combined, combinedKinds, combinedOpen, combinedOpenKinds, null);
                append_open_polyhedra(combinedNeg, combinedNegKinds, combinedOpen, combinedOpenKinds, solidBounds);
            }
            PolyhedraCount = polyCount;
            PolyhedraHook?.Invoke(combined, twoSided ? 1 : 0);
            if (twoSided)
                PolyhedraHook?.Invoke(combinedNeg, -1);
            if (ExtraComponentForTests != null)
                MeshEditor.Append(combined, ExtraComponentForTests);
            if (combined.TriangleCount == 0) {
                fail(OffsetStatus.Failed, "no valid offset polyhedra were produced");
                return false;
            }

            // Tie SafeRounding's maximum displacement to dWork (<= 5% of dWork, capped at default 1e-5 of diagonal)
            // so rounding repair at small d can never move the surface by multiples of d.
            AxisAlignedBox3d boolBounds = combined.CachedBounds;
            if (Mode != OffsetModes.DoubleSided)
                boolBounds.Contain(workMesh.CachedBounds);
            if (twoSided)   // (the plain union holds the polyhedra of both sides: the same bounds and the same displacement limit)
                boolBounds.Contain(combinedNeg.CachedBounds);
            double diagWork = safe_diag(boolBounds);
            double roundingMaxDisp = Math.Min(1e-5, 0.05 * dWork / Math.Max(1.0, diagWork));
            // relative to the input's diagonal (not the boolean's, which includes the offset polyhedra), so that "d >= 1e-4 of the diagonal keeps
            // the default" holds for the diagonal the user sees
            double diagInputWork = safe_diag(workMesh.CachedBounds);
            double roundingDegArea = smallOffsetFallback ? rounding_degenerate_area(dWork, diagInputWork) : CleanDegenerateArea;
            offsetRatio = dWork / diagInputWork;

            // 4. Exact 2-chain shared-wall cancellation (#2114 Approach A) + exact arrangement/winding boolean.
            //    Every emitted polyhedron P_i whose faces are strictly outward-oriented about its interior centroid
            //    satisfies w(P_i) in {0, 1} everywhere (so w(C) = sum w(P_i) >= 0). By linearity of winding numbers on
            //    PWN 2-cycles (Jacobson et al. 2013; Zhou et al. 2016), removing pairs of triangles with bit-identical
            //    exact vertex coordinates and opposite orientation leaves w(x) unchanged everywhere.
            //    - Outward: x in M U (U P_i) iff w(M) + w(C) >= 1 holds iff w(M) in {0, 1} and w(C) >= 0 everywhere.
            //      If any emitted polyhedron failed the strict positive-orientation check (nonPositivePolyhedron),
            //      fall back directly to the two-mesh Union(workMesh, combined). Otherwise pre-check workMesh alone
            //      (skipping output assembly/rounding): refuse InsideOut directly, jump straight to self-overlap
            //      resolution on WindingOutsideZeroOne (avoiding a wasted two-mesh union), or if clean cancel across
            //      workMesh + combined into a single unwelded 2-cycle (keeping an empty second operand so nm = 2 keeps
            //      the cell graph active). A pre-check above MaxPieces refuses the offset (the boolean below
            //      contains the input too); any other pre-check failure falls back unchanged.
            //    - Inward: keep workMesh as operand 0 of Difference(workMesh, cancelled) and cancel only within combined.
            //    - DoubleSided: cancel within combined alone (shared walls and opposite +/-n prism bottoms).
            bool usedSingleMeshOutward = false;
            int cancelledPairs = 0;
            DeepOverlapsCubed = 0;
            BoxOverlapsCubed = LeaveOutCoveredLines ? box_overlaps_cubed(twoSided ? appended(combined, combinedNeg) : combined, out DeepOverlapsCubed) : 0;
            UsedCoveredLines = LeaveOutCoveredLines && (BoxOverlapsCubed >= (double)MinBoxOverlaps * MinBoxOverlaps * MinBoxOverlaps || DeepOverlapsCubed >= MaxDeepOverlaps);
            // (#3278) set where both surfaces of the shell are computed apart: booleanOp gives the outer one, innerOp the inner one
            ExactMeshBoolean innerOp = null;
            Action surfaces_apart = null;
            void leave_out_covered(ExactMeshBoolean op, DMesh3 covers, OffsetModes surface)
            {
                op.CoverMesh = covers;
                op.CoverMinCrossings = MinCrossings;
                op.CoverMaxCrossings = MaxCrossings;
                op.CoversMayBeNegative = nonPositivePolyhedron;
                // (at an open rim the offset ends flat, nearer than the distance)
                if (CoreFraction > 0 && hasOpenOrOddEdge == false)
                    use_core(op, workMesh, covers, dWork, surface);
            }
            ExactMeshBoolean booleanOp = null;
            byte[] provMesh0Kinds = null;
            byte[] provMesh1Kinds = null;
            byte[] workMeshKinds = trackProv ? new byte[workMesh.MaxTriangleID] : null;
            byte[] combinedKindsArr = trackProv ? combinedKinds.ToArray() : null;
            if (Mode == OffsetModes.Outward) {
                if (nonPositivePolyhedron) {
                    NonPositivePolyhedronFallback = true;
                    OutwardPreCheckFellBack = true;
                    if (trackProv) { provMesh0Kinds = workMeshKinds; provMesh1Kinds = combinedKindsArr; }
                    booleanOp = track_boolean(new ExactMeshBoolean(workMesh, combined, ExactMeshBoolean.Operations.Union) {
                        SafeRounding = SafeRounding,
                        StrictRounding = SafeRounding,
                        AcceptThinRemovedThickness = accept_thin_bound(dWork),
                        RoundingMaxDisplacement = roundingMaxDisp, RoundingRetryOrders = RepairRetryOrders, RoundingConflictSearch = conflictRun,
                        RoundingDegenerateArea = roundingDegArea,
                        AllowOpenMeshes = false,
                        CountInsideOutCells = true,
                        MaxPieces = MaxPieces,
                        CellGraphMinMeshes = CellGraphMinMeshes,
                        CellGraphMinPatches = CellGraphMinPatches,
                        Cancellation = Cancellation
                    });
                } else {
                    var pre = new_input_check(workMesh);
                    bool preOk = pre.Compute();
                    OutwardPreCheckHook?.Invoke(pre);
                    if (!preOk && pre.Status == ExactMeshBoolean.BooleanStatus.Cancelled) {
                        fail(OffsetStatus.Cancelled, "cancelled during input winding pre-check");
                        return false;
                    }
                    if (!preOk && pre.Status == ExactMeshBoolean.BooleanStatus.BudgetExceeded) {
                        OutwardPreCheckFellBack = true;
                        fail_budget(pre);
                        return false;
                    }
                    bool workInsideOut = (pre.InsideOutCellsOfInput != null && pre.InsideOutCellsOfInput[0] > 0) || pre.InsideOutUndecided > 0;
                    bool workOutside01 = pre.WindingOutsideZeroOneOfInput != null && pre.WindingOutsideZeroOneOfInput[0];
                    if (preOk && workInsideOut) {
                        OutwardPreCheckFellBack = true;
                        OutwardDirectPreCheckExit = true;
                        UsedCellGraph = pre.UsedCellGraph;
                        BooleanPatches = pre.Patches;
                        BooleanPieces = pre.Counts.TryGetValue("pieces", out long prePieces) ? prePieces : 0;
                        BooleanCoplanarTests = pre.Counts.TryGetValue("coplanar_tests", out long preCop) ? preCop : 0;
                        fail(OffsetStatus.InsideOut, "closed input mesh contains an inside-out shell");
                        return false;
                    }
                    if (preOk && workOutside01) {
                        OutwardPreCheckFellBack = true;
                        OutwardDirectPreCheckExit = true;
                        UsedCellGraph = pre.UsedCellGraph;
                        BooleanPatches = pre.Patches;
                        BooleanPieces = pre.Counts.TryGetValue("pieces", out long prePieces) ? prePieces : 0;
                        BooleanCoplanarTests = pre.Counts.TryGetValue("coplanar_tests", out long preCop) ? preCop : 0;
                        return resolve_self_overlapping_work_mesh(workMesh, dWork, roundingMaxDisp, resolvedSelfOverlap,
                            out res, out booleanRoundingClean, out refWorkMesh, out refBoundaryEdges);
                    }
                    if (preOk) {
                        List<byte> outKinds = trackProv ? new List<byte>() : null;
                        DMesh3 cancelled = trackProv
                            ? CancelExactOppositeTriangles(workMesh, combined, out cancelledPairs, workMeshKinds, combinedKindsArr, outKinds)
                            : CancelExactOppositeTriangles(workMesh, combined, out cancelledPairs);
                        if (trackProv) provMesh0Kinds = outKinds.ToArray();
                        usedSingleMeshOutward = true;
                        booleanOp = track_boolean(new ExactMeshBoolean(cancelled, new DMesh3(), ExactMeshBoolean.Operations.Union) {
                            SafeRounding = SafeRounding,
                            StrictRounding = SafeRounding,
                        AcceptThinRemovedThickness = accept_thin_bound(dWork),
                            RoundingMaxDisplacement = roundingMaxDisp, RoundingRetryOrders = RepairRetryOrders, RoundingConflictSearch = conflictRun,
                            RoundingDegenerateArea = roundingDegArea,
                            AllowOpenMeshes = false,
                            CountInsideOutCells = false,
                            MaxPieces = MaxPieces,
                            CellGraphMinMeshes = CellGraphMinMeshes,
                            CellGraphMinPatches = CellGraphMinPatches,
                            Cancellation = Cancellation
                        });
                    } else {
                        OutwardPreCheckFellBack = true;
                        if (trackProv) { provMesh0Kinds = workMeshKinds; provMesh1Kinds = combinedKindsArr; }
                        booleanOp = track_boolean(new ExactMeshBoolean(workMesh, combined, ExactMeshBoolean.Operations.Union) {
                            SafeRounding = SafeRounding,
                            StrictRounding = SafeRounding,
                        AcceptThinRemovedThickness = accept_thin_bound(dWork),
                            RoundingMaxDisplacement = roundingMaxDisp, RoundingRetryOrders = RepairRetryOrders, RoundingConflictSearch = conflictRun,
                            RoundingDegenerateArea = roundingDegArea,
                            AllowOpenMeshes = false,
                            CountInsideOutCells = true,
                            MaxPieces = MaxPieces,
                            CellGraphMinMeshes = CellGraphMinMeshes,
                            CellGraphMinPatches = CellGraphMinPatches,
                            Cancellation = Cancellation
                        });
                    }
                }
            } else if (Mode == OffsetModes.Inward) {
                List<byte> outKinds = trackProv ? new List<byte>() : null;
                DMesh3 cancelled = trackProv
                    ? CancelExactOppositeTriangles(null, combined, out cancelledPairs, null, combinedKindsArr, outKinds)
                    : CancelExactOppositeTriangles(null, combined, out cancelledPairs);
                if (trackProv) { provMesh0Kinds = workMeshKinds; provMesh1Kinds = outKinds.ToArray(); }
                booleanOp = track_boolean(new ExactMeshBoolean(workMesh, cancelled, ExactMeshBoolean.Operations.Difference) {
                    SafeRounding = SafeRounding,
                    StrictRounding = SafeRounding,
                        AcceptThinRemovedThickness = accept_thin_bound(dWork),
                    RoundingMaxDisplacement = roundingMaxDisp, RoundingRetryOrders = RepairRetryOrders, RoundingConflictSearch = conflictRun,
                    RoundingDegenerateArea = roundingDegArea,
                    AllowOpenMeshes = false,
                    CountInsideOutCells = true,
                    MaxPieces = MaxPieces,
                    CellGraphMinMeshes = CellGraphMinMeshes,
                    CellGraphMinPatches = CellGraphMinPatches,
                    Cancellation = Cancellation
                });
            } else if (twoSided) {
                // (#3278) the shell is Outward minus Inward: X = M + (polyhedra outside) has winding >= 1 in the outward offset, Y = M - (polyhedra inside) has winding >= 1 in
                // the inward one (M is 0 or 1, the polyhedra are >= 0). In a plain union the part of a corner that lies on the other side of M would stay.
                // The polyhedra S of open parts are in both: X = M + C_out + S, Y = M - C_in - S. Outside M, Y <= 0 and X - Y is C_out or S; inside, Y >= 1 exactly where neither C_in nor S is
                List<byte> xKinds = trackProv ? new List<byte>() : null, yKinds = trackProv ? new List<byte>() : null;
                byte[] solidsKinds = trackProv ? new byte[solids.MaxTriangleID] : null;   // (as workMeshKinds)
                ExactMeshBoolean shell_boolean(DMesh3 a, DMesh3 b, ExactMeshBoolean.Operations operation) => track_boolean(new ExactMeshBoolean(a, b, operation) {
                    CullOutsideA = false,   // (a culled triangle switches the cell graph off, which costs far more here: 101954 took 1.5 times as long)
                    SafeRounding = SafeRounding,
                    StrictRounding = SafeRounding,
                    AcceptThinRemovedThickness = accept_thin_bound(dWork),
                    RoundingMaxDisplacement = roundingMaxDisp, RoundingRetryOrders = RepairRetryOrders, RoundingConflictSearch = conflictRun,
                    RoundingDegenerateArea = roundingDegArea,
                    AllowOpenMeshes = false,
                    MaxPieces = MaxPieces,
                    CellGraphMinMeshes = CellGraphMinMeshes,
                    CellGraphMinPatches = CellGraphMinPatches,
                    Cancellation = Cancellation
                });
                DMesh3 polyhedraInside = UsedCoveredLines ? new DMesh3(combinedNeg) : null;
                combinedNeg.ReverseOrientation(false);
                DMesh3 outer = CancelExactOppositeTriangles(solids, combined, out cancelledPairs, solidsKinds, combinedKindsArr, xKinds);
                DMesh3 inner = CancelExactOppositeTriangles(solids, combinedNeg, out int cancelledInner, solidsKinds, trackProv ? combinedNegKinds.ToArray() : null, yKinds);
                cancelledPairs += cancelledInner;
                if (trackProv) { provMesh0Kinds = xKinds.ToArray(); provMesh1Kinds = yKinds.ToArray(); }
                booleanOp = shell_boolean(outer, inner, ExactMeshBoolean.Operations.Difference);
                if (UsedCoveredLines) {
                    // Where covered cut lines are left out (docs/design/MITERED_COVERED_CUT_LINES.md) the two surfaces of the shell come from two booleans: X >= 1 is Outward, and M without
                    // the polyhedra inside and S is Inward. The covers are sound for each of them, but not for X - Y: a corner of C_out that runs through M covers a part of the inner surface,
                    // so that boolean is only asked whether they pay. The outer surface lies outside M and the inner one inside, both about d away from it, so they do not meet
                    booleanOp.OnlyAskCovers = true;
                    surfaces_apart = () => {
                        booleanOp = shell_boolean(outer, new DMesh3(), ExactMeshBoolean.Operations.Union);
                        innerOp = shell_boolean(solids, CancelExactOppositeTriangles(null, polyhedraInside, out _), ExactMeshBoolean.Operations.Difference);
                        // (the shell is judged as a whole, and the inner surface is smaller than the outer one, with a far sheet much smaller)
                        innerOp.RoundingDegenerateDiagonal = safe_diag(outer.CachedBounds);
                        leave_out_covered(booleanOp, combined, OffsetModes.Outward);
                        leave_out_covered(innerOp, polyhedraInside, OffsetModes.Inward);
                        provMesh1Kinds = null;
                    };
                    leave_out_covered(booleanOp, appended(combined, polyhedraInside), OffsetModes.DoubleSided);
                }
            } else {
                List<byte> outKinds = trackProv ? new List<byte>() : null;
                DMesh3 cancelled = trackProv
                    ? CancelExactOppositeTriangles(null, combined, out cancelledPairs, null, combinedKindsArr, outKinds)
                    : CancelExactOppositeTriangles(null, combined, out cancelledPairs);
                if (trackProv) provMesh0Kinds = outKinds.ToArray();
                booleanOp = track_boolean(new ExactMeshBoolean(cancelled, new DMesh3(), ExactMeshBoolean.Operations.Union) {
                    SafeRounding = SafeRounding,
                    StrictRounding = SafeRounding,
                        AcceptThinRemovedThickness = accept_thin_bound(dWork),
                    RoundingMaxDisplacement = roundingMaxDisp, RoundingRetryOrders = RepairRetryOrders, RoundingConflictSearch = conflictRun,
                    RoundingDegenerateArea = roundingDegArea,
                    AllowOpenMeshes = false,
                    MaxPieces = MaxPieces,
                    CellGraphMinMeshes = CellGraphMinMeshes,
                    CellGraphMinPatches = CellGraphMinPatches,
                    Cancellation = Cancellation
                });
            }

            CancelledTrianglePairs = cancelledPairs;
            if (UsedCoveredLines) {
                bool inputChecked = true;
                if (Mode == OffsetModes.Inward || (Mode == OffsetModes.Outward && usedSingleMeshOutward == false)) {
                    // (Outward in one mesh: checked above.) The boolean below no longer sees every cell of the input, so its winding numbers are checked alone
                    ExactMeshBoolean pre = new_input_check(workMesh);
                    inputChecked = pre.Compute();
                    if (inputChecked == false && pre.Status == ExactMeshBoolean.BooleanStatus.Cancelled) {
                        fail(OffsetStatus.Cancelled, "cancelled during input winding pre-check");
                        return false;
                    }
                    if (inputChecked == false && pre.Status == ExactMeshBoolean.BooleanStatus.BudgetExceeded) {
                        fail_budget(pre);
                        return false;
                    }
                    if (inputChecked && (pre.InsideOutCellsOfInput[0] > 0 || pre.InsideOutUndecided > 0)) {
                        fail(OffsetStatus.InsideOut, "closed input mesh contains an inside-out shell");
                        return false;
                    }
                    if (inputChecked && pre.WindingOutsideZeroOneOfInput != null && pre.WindingOutsideZeroOneOfInput[0])
                        return resolve_self_overlapping_work_mesh(workMesh, dWork, roundingMaxDisp, resolvedSelfOverlap,
                            out res, out booleanRoundingClean, out refWorkMesh, out refBoundaryEdges);
                }
                if (inputChecked && !twoSided)
                    leave_out_covered(booleanOp, combined, Mode);
            }
            PiecesStageHook?.Invoke(workMesh, combined);
            bool booleanOk = booleanOp.Compute();
            if (!booleanOk && surfaces_apart != null && booleanOp.UsedCovers) {
                surfaces_apart();
                booleanOk = booleanOp.Compute();
            }
            CoreCulled = booleanOp.CoreCulled;
            CoreFellBack = booleanOp.CoreFellBack;
            if (trackProv) {
                ArrangementProvenanceHook(new ArrangementProvenanceSnapshot {
                    Boolean = booleanOp,
                    Mesh0Kinds = provMesh0Kinds,
                    Mesh1Kinds = provMesh1Kinds,
                    UsedSingleMeshOutward = usedSingleMeshOutward,
                    PrismPolyCount = prismPolyCount,
                    WedgePolyCount = wedgePolyCount,
                    CornerPolyCount = cornerPolyCount,
                    FillerPolyCount = fillerPolyCount,
                    CombinedPreCancelTris = combined.TriangleCount,
                    CancelledPairs = cancelledPairs,
                    CornerTriCounts = cornerTriCounts
                });
            }
            Crossings = booleanOp.CoverCrossings;
            DeepCrossings = booleanOp.CoverDeepCrossings;
            UsedCoveredLines = booleanOp.UsedCovers;
            UsedCellGraph = booleanOp.UsedCellGraph;
            BooleanPatches = booleanOp.Patches;
            BooleanPieces = booleanOp.Counts.TryGetValue("pieces", out long bp) ? bp : 0;
            BooleanCoplanarTests = booleanOp.Counts.TryGetValue("coplanar_tests", out long bc) ? bc : 0;
            ExactMeshBoolean outerOp = booleanOp;
            if (booleanOk && innerOp != null) {
                booleanOp = innerOp;    // (its refusal is the one reported below)
                booleanOk = innerOp.Compute();
                Crossings = Math.Max(Crossings, innerOp.CoverCrossings);
                DeepCrossings = Math.Max(DeepCrossings, innerOp.CoverDeepCrossings);
                UsedCoveredLines |= innerOp.UsedCovers;
                CoreCulled += innerOp.CoreCulled;
                CoreFellBack |= innerOp.CoreFellBack;
                BooleanPatches += innerOp.Patches;
                BooleanPieces += innerOp.Counts.TryGetValue("pieces", out bp) ? bp : 0;
                BooleanCoplanarTests += innerOp.Counts.TryGetValue("coplanar_tests", out bc) ? bc : 0;
            }
            if (!booleanOk && booleanOp.Status == ExactMeshBoolean.BooleanStatus.Cancelled) {
                fail(OffsetStatus.Cancelled, "cancelled during exact boolean");
                return false;
            }
            if (!booleanOk && booleanOp.Status == ExactMeshBoolean.BooleanStatus.BudgetExceeded) {
                fail_budget(booleanOp);
                return false;
            }

            if ((Mode == OffsetModes.Outward || Mode == OffsetModes.Inward) && !usedSingleMeshOutward
                && ((booleanOp.InsideOutCellsOfInput != null && booleanOp.InsideOutCellsOfInput[0] > 0)
                    || booleanOp.InsideOutUndecided > 0)) {
                fail(OffsetStatus.InsideOut, "closed input mesh contains an inside-out shell");
                return false;
            }

            // If a closed input has winding outside {0, 1}:
            //   1) First check whether any cell has negative winding (e.g. a partially overlapping reversed shell
            //      or two coincident reversed shells whose parity is even): always refuse as InsideOut.
            //   2) Otherwise all non-zero cells have winding >= 1 (overlapping or nested same-orientation shells):
            //      resolve once via exact self-union (cells with winding >= 1 become the solid) and re-offset.
            if ((Mode == OffsetModes.Inward || Mode == OffsetModes.Outward) && !usedSingleMeshOutward
                && booleanOp.WindingOutsideZeroOneOfInput != null
                && booleanOp.WindingOutsideZeroOneOfInput[0]) {
                return resolve_self_overlapping_work_mesh(workMesh, dWork, roundingMaxDisp, resolvedSelfOverlap,
                    out res, out booleanRoundingClean, out refWorkMesh, out refBoundaryEdges);
            }

            if (!booleanOk) {
                refusedForDegenerate = booleanOp.Status == ExactMeshBoolean.BooleanStatus.RoundingNotClean;
                plainUnionCanHelp |= refusedForDegenerate && (exactShells || sheetTipCuts > 0);
                refusedBySlivers = refusedForDegenerate && RefusedBySlivers(booleanOp, AcceptThinFraction * dWork);
                refusedByConflict |= refusedForDegenerate && booleanOp.Rounding != null && (booleanOp.Rounding.RemainingIntersections > 0 || booleanOp.Rounding.RemainingFalseContacts > 0);
                fail(OffsetStatus.Failed, "exact boolean failed (" + booleanOp.Status + "): " + booleanOp.Error);
                return false;
            }

            res = booleanOp.Result;
            booleanRoundingClean = booleanOp.RoundingClean;
            AcceptedRemovedVolume += booleanOp.AcceptedRemovedVolume;
            if (booleanOp.Counts.TryGetValue("rounding_accepted_removed", out long acceptedCount))
                AcceptedRemovedComponents += (int)acceptedCount;
            if (innerOp != null) {
                DMesh3 innerSurface = res;
                res = outerOp.Result;
                if (innerSurface != null && innerSurface.TriangleCount > 0) {
                    innerSurface.ReverseOrientation(false);
                    MeshEditor.Append(res, innerSurface);
                }
                booleanRoundingClean &= outerOp.RoundingClean;
                AcceptedRemovedVolume += outerOp.AcceptedRemovedVolume;
                if (outerOp.Counts.TryGetValue("rounding_accepted_removed", out acceptedCount))
                    AcceptedRemovedComponents += (int)acceptedCount;
            }
            refWorkMesh = workMesh;
            refBoundaryEdges = boundaryEdgeSegs;

            if (res != null && res.TriangleCount > 0) {
                if (!verify_result_distances(res, workMesh, boundaryEdgeSegs, dWork)) {
                    plainUnionCanHelp |= touchingSolids || sheetTipCuts > 0 || innerOp != null;
                    return false;
                }
                if (SimplifyFlatRegions) {
                    if (!try_simplify_coplanar_faces(ref res, workMesh, boundaryEdgeSegs, dWork, diagWork))
                        return false;
                }
            }
            return true;
        }

        // the boolean of the offset polyhedra, or the check of the input alone, has more pieces than MaxPieces
        void fail_budget(ExactMeshBoolean op)
        {
            fail(OffsetStatus.BudgetExceeded, "the exact boolean of the offset polyhedra would have "
                + (op.Counts.TryGetValue("predicted_pieces", out long predicted) ? predicted.ToString(System.Globalization.CultureInfo.InvariantCulture) : "more")
                + " pieces, more than MaxPieces = " + MaxPieces.ToString(System.Globalization.CultureInfo.InvariantCulture));
        }

        // the classification of the closed input alone: inside-out cells and winding numbers outside 0 and 1, no output
        ExactMeshBoolean new_input_check(DMesh3 workMesh)
        {
            return new ExactMeshBoolean(workMesh, new DMesh3(), ExactMeshBoolean.Operations.Union) {
                SafeRounding = false,
                AllowOpenMeshes = false,
                CountInsideOutCells = true,
                RetainClassification = true,
                SkipMeshOutput = true,
                MaxPieces = MaxPieces,
                CellGraphMinMeshes = CellGraphMinMeshes,
                CellGraphMinPatches = CellGraphMinPatches,
                Cancellation = Cancellation
            };
        }

        bool resolve_self_overlapping_work_mesh(DMesh3 workMesh, double dWork, double roundingMaxDisp, bool resolvedSelfOverlap,
            out DMesh3 res, out bool booleanRoundingClean, out DMesh3 refWorkMesh, out List<(Vector3d a, Vector3d b)> refBoundaryEdges)
        {
            res = null;
            booleanRoundingClean = false;
            refWorkMesh = null;
            refBoundaryEdges = null;
            if (resolvedSelfOverlap) {
                fail(OffsetStatus.InvalidInput, "closed input mesh still contains cells with winding number above 1 after self-union");
                return false;
            }
            var negCheck = new ExactMeshBoolean(new[] { workMesh, new DMesh3() }, w => w[0] < 0) {
                SafeRounding = false,
                AllowOpenMeshes = false,
                Cancellation = Cancellation
            };
            if (!negCheck.Compute()) {
                if (negCheck.Status == ExactMeshBoolean.BooleanStatus.Cancelled) {
                    fail(OffsetStatus.Cancelled, "cancelled during negative-winding check");
                    return false;
                }
                fail(OffsetStatus.InvalidInput, "failed to verify winding sign of closed input (" + negCheck.Status + "): " + negCheck.Error);
                return false;
            }
            if (negCheck.Result != null && negCheck.Result.TriangleCount > 0) {
                fail(OffsetStatus.InsideOut, "closed input mesh contains a negative-winding (inside-out) region");
                return false;
            }

            var selfUnion = track_boolean(new ExactMeshBoolean(workMesh, new DMesh3(), ExactMeshBoolean.Operations.Union) {
                SafeRounding = SafeRounding,
                StrictRounding = SafeRounding,
                AcceptThinRemovedThickness = 0,     // (the self-union rewrites the input: nothing may be dropped from it, #2642)
                RoundingMaxDisplacement = roundingMaxDisp, RoundingRetryOrders = RepairRetryOrders, RoundingConflictSearch = conflictRun,
                AllowOpenMeshes = false,
                CountInsideOutCells = true,
                Cancellation = Cancellation
            });
            if (!selfUnion.Compute()) {
                if (selfUnion.Status == ExactMeshBoolean.BooleanStatus.Cancelled) {
                    fail(OffsetStatus.Cancelled, "cancelled during self-overlap resolution");
                    return false;
                }
                fail(OffsetStatus.InvalidInput, "failed to resolve self-overlapping closed input (" + selfUnion.Status + "): " + selfUnion.Error);
                return false;
            }
            if ((selfUnion.InsideOutCellsOfInput != null && selfUnion.InsideOutCellsOfInput[0] > 0)
                || selfUnion.InsideOutUndecided > 0) {
                fail(OffsetStatus.InsideOut, "closed input mesh contains an inside-out shell");
                return false;
            }
            if (selfUnion.Result == null || selfUnion.Result.TriangleCount == 0) {
                fail(OffsetStatus.InvalidInput, "self-union of closed input produced an empty mesh");
                return false;
            }
            extract_welded_work_mesh(selfUnion.Result, out Vector3d[] resolvedVerts, out List<Index3i> resolvedTris);
            if (resolvedTris.Count == 0) {
                fail(OffsetStatus.InvalidInput, "self-union of closed input produced no valid triangles");
                return false;
            }
            return compute_in_work_frame(resolvedVerts, resolvedTris, dWork, resolvedSelfOverlap: true,
                out res, out booleanRoundingClean, out refWorkMesh, out refBoundaryEdges);
        }

        readonly struct ExactPosKey : IEquatable<ExactPosKey>
        {
            public readonly long X, Y, Z;

            public ExactPosKey(Vector3d v)
            {
                X = BitConverter.DoubleToInt64Bits(v.x == 0.0 ? 0.0 : v.x);
                Y = BitConverter.DoubleToInt64Bits(v.y == 0.0 ? 0.0 : v.y);
                Z = BitConverter.DoubleToInt64Bits(v.z == 0.0 ? 0.0 : v.z);
            }

            public bool Equals(ExactPosKey o) => X == o.X && Y == o.Y && Z == o.Z;
            public override bool Equals(object obj) => obj is ExactPosKey o && Equals(o);

            public override int GetHashCode()
            {
                ulong h = (ulong)X * 0x9E3779B97F4A7C15UL;
                h = (h ^ (ulong)Y) * 0xBF58476D1CE4E5B9UL;
                h = (h ^ (ulong)Z) * 0x94D049BB133111EBUL;
                return (int)(h ^ (h >> 32));
            }
        }

        readonly struct OrientedTriKey : IEquatable<OrientedTriKey>
        {
            public readonly int A, B, C;

            public OrientedTriKey(int a, int b, int c) { A = a; B = b; C = c; }

            public bool Equals(OrientedTriKey o) => A == o.A && B == o.B && C == o.C;
            public override bool Equals(object obj) => obj is OrientedTriKey o && Equals(o);

            public override int GetHashCode()
            {
                ulong h = ((ulong)(uint)A << 32) | (uint)B;
                h *= 0x9E3779B97F4A7C15UL;
                h = (h ^ (uint)C) * 0xBF58476D1CE4E5B9UL;
                return (int)(h ^ (h >> 32));
            }
        }

        // Exact algebraic 2-chain cancellation: welds vertex positions by bit-exact coordinates (-0 normalized to +0,
        // never any tolerance) and cancels opposite-oriented triangle pairs ((a,b,c) against (a,c,b)) pairwise to zero.
        // Same-orientation duplicates are never cancelled (their multiplicities add). Surviving triangles are emitted
        // unwelded in deterministic original order so non-manifold edges keep balanced half-edge counts under
        // ExactMeshBoolean (AllowOpenMeshes = false).
        static void fill_kinds_to(List<byte> kinds, int targetCount, byte kind)
        {
            while (kinds.Count < targetCount)
                kinds.Add(kind);
        }

        internal static DMesh3 CancelExactOppositeTriangles(DMesh3 meshA, DMesh3 meshB, out int cancelledPairs)
        {
            return CancelExactOppositeTriangles(meshA, meshB, out cancelledPairs, null, null, null);
        }

        internal static DMesh3 CancelExactOppositeTriangles(DMesh3 meshA, DMesh3 meshB, out int cancelledPairs,
            byte[] srcKindsA, byte[] srcKindsB, List<byte> outKinds)
        {
            int estTris = (meshA != null ? meshA.TriangleCount : 0) + (meshB != null ? meshB.TriangleCount : 0);
            var posMap = new Dictionary<ExactPosKey, int>(estTris);
            int nextPosId = 0;
            var entries = new List<(OrientedTriKey key, int sign, Vector3d va, Vector3d vb, Vector3d vc)>(estTris);
            List<byte> entryKinds = outKinds != null ? new List<byte>(estTris) : null;
            var balance = new Dictionary<OrientedTriKey, int>(estTris);

            void Collect(DMesh3 m, byte[] srcKinds)
            {
                if (m == null) return;
                foreach (int tid in m.TriangleIndices()) {
                    Index3i t = m.GetTriangle(tid);
                    Vector3d va = m.GetVertex(t.a), vb = m.GetVertex(t.b), vc = m.GetVertex(t.c);
                    var ka = new ExactPosKey(va);
                    if (!posMap.TryGetValue(ka, out int pa)) { pa = nextPosId++; posMap[ka] = pa; }
                    var kb = new ExactPosKey(vb);
                    if (!posMap.TryGetValue(kb, out int pb)) { pb = nextPosId++; posMap[kb] = pb; }
                    var kc = new ExactPosKey(vc);
                    if (!posMap.TryGetValue(kc, out int pc)) { pc = nextPosId++; posMap[kc] = pc; }
                    if (pa == pb || pb == pc || pc == pa)
                        continue;

                    // Cyclic rotation so the smallest welded position id is first (preserves orientation).
                    int x = pa, y = pb, z = pc;
                    if (pb < pa && pb < pc) { x = pb; y = pc; z = pa; }
                    else if (pc < pa && pc < pb) { x = pc; y = pa; z = pb; }

                    int sign;
                    OrientedTriKey key;
                    if (y < z) { key = new OrientedTriKey(x, y, z); sign = +1; }
                    else { key = new OrientedTriKey(x, z, y); sign = -1; }

                    entries.Add((key, sign, va, vb, vc));
                    if (entryKinds != null)
                        entryKinds.Add(srcKinds != null && tid < srcKinds.Length ? srcKinds[tid] : (byte)0);
                    balance.TryGetValue(key, out int cur);
                    balance[key] = cur + sign;
                }
            }

            Collect(meshA, srcKindsA);
            Collect(meshB, srcKindsB);

            var outMesh = new DMesh3();
            int kept = 0;
            for (int i = 0; i < entries.Count; ++i) {
                var e = entries[i];
                if (!balance.TryGetValue(e.key, out int bal) || bal == 0)
                    continue;
                if ((bal > 0 && e.sign > 0) || (bal < 0 && e.sign < 0)) {
                    int ia = outMesh.AppendVertex(e.va);
                    int ib = outMesh.AppendVertex(e.vb);
                    int ic = outMesh.AppendVertex(e.vc);
                    outMesh.AppendTriangle(ia, ib, ic);
                    if (outKinds != null)
                        outKinds.Add(entryKinds[i]);
                    balance[e.key] = bal - e.sign;
                    kept++;
                }
            }
            cancelledPairs = (entries.Count - kept) / 2;
            return outMesh;
        }

        // ---- The convex Inward inset (#1806) ----
        //
        // For a closed solid S that is convex, the inward mitered offset by d is S intersected with the half-spaces of its face planes moved inward by d:
        //   inset(S) = S  \  (union of the inward face prisms) = intersection over the faces f of { x : n_f . x <= c_f - d }.
        // Proof. A point x of S has min_f dist(x, plane f) = dist(x, boundary of S): the ball of that radius around x lies inside every half-space of S, hence in S
        // (a convex S is the intersection of its face half-spaces). Let f be the face with the least plane distance r. The ball touches plane f at the projection p of
        // x, and p lies in S, so in S intersected with plane f, which is the (planar) face f, whose triangles' prisms cover p's column: x is in the prism of one
        // triangle of f if its depth r is at most d. Conversely a point in a prism of f has plane distance at most d. So the shell, the union of the prisms, is exactly
        // { x in S : min_f dist(x, plane f) <= d }, and S minus it is { x in S : n_f . x < c_f - d for all f }, the open polytope whose closure is the intersection above.
        // A convex solid has no reflex edge and no wedge or corner polyhedron is emitted for it in Inward mode (only the reflex edges of S have them), so the prisms
        // are all that the general path puts into its arrangement; the miter limit does not act. The fast path therefore computes the same solid.
        //
        // Convexity is decided by exact Orient3d with a tolerance tau (see the constants): the mesh is a closed connected manifold with V - E + F = 2 (a sphere) all of whose
        // faces have every vertex on their inner side or on their plane, or on the outer side by at most tau (exact Orient3d first; the distance, with its own rounding
        // added so that a true value above tau is never accepted, only for the outer-side hits). With tau = 0 every face lies in the boundary of P, the intersection of the
        // face half-spaces, and a closed connected surface inside the sphere that is the boundary of P is all of it, so S = P is convex. The tolerance is there because a convex
        // input from a generator is not exactly convex: the cone of #1806 (float radii) has quads that are planar only up to 1e-14, a rotated or UTM-shifted box up to the
        // ulp of its coordinates, and an exact test would send every such input to the general path. A solid convex within tau has reflex edges of depth at most tau; the
        // general path would add wedges of that size to an otherwise identical shell, so the inset differs by O(tau), far below the 5 % of d that the rounding repair may move
        // vertices and the 5 % of d of the distance check that every fast result passes. The test costs faces times vertices exact predicates, bounded by
        // ConvexInsetCheckBudget (about 4 million, 0.2 s); a larger solid takes the general path. Coplanar neighbouring faces are allowed.
        //
        // Soundness of the tolerance, in one place: the general path's shell for such an input is the fast path's plus wedges at the reflex edges (depth <= tau = 1e-3 d), so
        // the exact insets differ by O(tau); the welds move a vertex by at most 1e-3 d; both are far below the 5 % of d that the rounding repair of the general path may
        // move vertices and the 5 % of d of the distance window that the fast result must pass as well. A nearly convex input can therefore get another triangulation
        // than the general path would give (one fan per plane against the arrangement's), the same solid within those bounds.
        //
        // The result is the polytope clipped from a box by the shifted planes (one per patch of coplanar faces), emitted as fans. It goes through the checks of the
        // general path's result (closed, manifold, no self-intersection, the vertex distances to the input); if one fails, or the polytope is degenerate, the general
        // path runs as if the fast path did not exist (ConvexInsetFellBack). An empty inset is decided with a margin: empty also with the planes moved by ConvexInsetEmptyMarginFactor d less;
        // an empty inset only within that margin takes the general path. The polytope's vertices within 1e-3 d of each other are welded (ConvexInsetWeldFactor d) after every plane (where n shifted planes
        // meet in an apex, as at a needle tip, the input's own noise scatters their rounded intersection points; as separate vertices they make slivers and failing cap loops).
        bool try_convex_inset(Vector3d[] workVerts, List<Index3i> tris, Vector3d[] faceNormal, int[] patchId, List<long> edgeKeys,
            Dictionary<long, List<HalfEdgeInc>> edgeInc, List<int>[] vertTris, DMesh3 workMesh, double dWork, out DMesh3 res, out bool empty)
        {
            res = null;
            empty = false;
            int nt = tris.Count;
            // tau: see the constants
            double tau = Math.Min(ConvexInsetMaxToleranceFactor * dWork, Math.Max(ConvexInsetTolerance * dWork, ConvexInsetUlps * convexNoiseWork));
            if (!is_convex_sphere(workVerts, tris, edgeKeys, edgeInc, vertTris, ConvexInsetCheckBudget, tau))
                return false;
            if (anchored_signed_volume(workVerts, tris) <= 0)
                return false;

            // the planes: one per patch of coplanar faces (the canonical normal of the general path, through the least n . v of the patch's corners) where the patch is flat within
            // tau, which is every patch of a generator's mesh or a rotated box: faces coplanar up to rounding give planes 1e-10 apart, whose clipping leaves slivers.
            // A patch whose corners lie more than tau above that plane bulges (CoplanarDotThreshold merges faces whose normals differ by up to 1.4e-5 rad, a tent of
            // that slope over a face of 2 is 1e-5 high): one plane for it would cut it at its deepest corner, up to the sag deeper than the true inset, so each of its
            // faces gets its own plane, with its own unit normal through its own least corner, as the general path extrudes every triangle from its own position
            var planeNormal = new List<Vector3d>();
            var planeBase = new List<double>();
            var planeSrc = new List<int[]>();      // the input vertices each plane stands for
            var patchTris = new Dictionary<int, List<int>>();
            var patchOrder = new List<int>();
            double maxCoord = 0;
            for (int t = 0; t < nt; ++t) {
                if (!patchTris.TryGetValue(patchId[t], out List<int> list)) {
                    patchTris[patchId[t]] = list = new List<int>();
                    patchOrder.Add(patchId[t]);
                }
                list.Add(t);
                Index3i f = tris[t];
                maxCoord = Math.Max(maxCoord, Math.Max(max_abs(workVerts[f.a]), Math.Max(max_abs(workVerts[f.b]), max_abs(workVerts[f.c]))));
            }
            foreach (int pid in patchOrder) {
                var list = patchTris[pid];
                Vector3d n = faceNormal[list[0]];
                double least = double.MaxValue, most = double.MinValue;
                var srcVerts = new HashSet<int>();
                foreach (int t in list) {
                    Index3i f = tris[t];
                    foreach (int v in new[] { f.a, f.b, f.c }) {
                        srcVerts.Add(v);
                        double h = n.Dot(workVerts[v]);
                        least = Math.Min(least, h);
                        most = Math.Max(most, h);
                    }
                }
                if (ConvexInsetForcePatchPlanes || most - least <= tau) {
                    planeNormal.Add(n);
                    planeBase.Add(least);
                    { var sa = new int[srcVerts.Count]; srcVerts.CopyTo(sa); planeSrc.Add(sa); }
                    continue;
                }
                foreach (int t in list) {
                    Index3i f = tris[t];
                    Vector3d a = workVerts[f.a], b = workVerts[f.b], c = workVerts[f.c];
                    Vector3d nt1 = (b - a).Cross(c - a).Normalized;
                    planeNormal.Add(nt1);
                    planeBase.Add(Math.Min(nt1.Dot(a), Math.Min(nt1.Dot(b), nt1.Dot(c))));
                    planeSrc.Add(new[] { f.a, f.b, f.c });
                }
            }
            var normals = planeNormal.ToArray();
            var bases = planeBase.ToArray();
            double eps = 1e-9 * dWork;
            // the margin of the emptiness decision: 1e-3 d, or tau if that is larger (a polytope of a nearly convex input is only as exact as its planes)
            double margin = Math.Max(ConvexInsetEmptyMarginFactor * dWork, tau);

            DMesh3 candidate = clip_inset(normals, bases, dWork, maxCoord, eps, out bool clipEmpty);
            if (clipEmpty) {
                // empty: also with the planes moved by the margin less, else the boundary case is the general path's
                clip_inset(normals, bases, dWork - margin, maxCoord, eps, out bool lessEmpty);
                if (is_cancelled())
                    return false;
                if (lessEmpty) {
                    empty = true;
                    return true;
                }
                ConvexInsetFellBack = true;
                return false;
            }
            if (candidate == null || candidate.TriangleCount == 0) {
                ConvexInsetFellBack = true;
                return false;
            }
            if (ConvexInsetResultHook != null)
                candidate = ConvexInsetResultHook(candidate);
            // the checks of the general path's result (also with SafeRounding off: the fast path has no other judge), and the one it promises besides: no vertex deeper than d
            // by more than the tolerance and the weld (a vertex of the inset of a convex solid is at the distance d from the input; the lower bound 0.95 d is in the core check)
            if (candidate == null || candidate.TriangleCount == 0
                || MeshRobustRepair.NotCleanReason(candidate, checkSelfIntersections: true) != ""
                || !verify_result_distances_core(candidate, workMesh, null, dWork, Mode, MiterLimit, Cancellation, out _, out _)
                || !convex_result_distances_ok(candidate, workMesh, dWork, tau + ConvexInsetWeldFactor * dWork)
                || !convex_planes_not_too_deep(workVerts, normals, bases, planeSrc, dWork, tau + ConvexInsetWeldFactor * dWork)) {
                if (is_cancelled())
                    return false;
                ConvexInsetFellBack = true;
                return false;
            }
            res = candidate;
            return true;
        }

        // the vertices of the fast result are at the distance d from the input, within slack (tau and the weld) and the rounding of the distance (64 ulp of the coordinate size):
        // not deeper than d + slack (nearest triangle) and not shallower than d - slack. The distance from a point of a convex solid to its boundary is concave, so its minimum
        // over a facet is at the facet's vertices and this lower bound is sufficient; the maximum can lie inside a facet, which convex_planes_not_too_deep covers.
        static bool convex_result_distances_ok(DMesh3 resWork, DMesh3 inputWork, double dWork, double slack)
        {
            var tree = new DMeshAABBTree3(inputWork, autoBuild: true);
            foreach (int vid in resWork.VertexIndices()) {
                Vector3d v = resWork.GetVertex(vid);
                tree.FindNearestTriangleByClosestPoint(v, out double dist);
                double ulpSlack = ExactPoint3.ScaleB(1.0, pow2_exp(Math.Max(1.0, max_abs(v))) - 46);
                if (!(dist <= dWork + slack + ulpSlack) || !(dist >= dWork - slack - ulpSlack))
                    return false;
            }
            return true;
        }

        // the facet of a plane is the inset of the faces it was made from, so every input vertex of those faces must lie within d + slack of the shifted plane (signed distance
        // along the facet's normal): a patch that bulges above its plane by the sag s is cut s too deep, and only an interior point of the facet, not its vertices, sees it
        static bool convex_planes_not_too_deep(Vector3d[] workVerts, Vector3d[] normals, double[] bases, List<int[]> planeSrc, double dWork, double slack)
        {
            for (int k = 0; k < normals.Length; ++k) {
                foreach (int v in planeSrc[k]) {
                    Vector3d p = workVerts[v];
                    double ulpSlack = ExactPoint3.ScaleB(1.0, pow2_exp(Math.Max(1.0, max_abs(p))) - 46);
                    // signed distance of p inside the shifted plane n . x = base - d
                    if (!(normals[k].Dot(p) - (bases[k] - dWork) <= dWork + slack + ulpSlack))
                        return false;
                }
            }
            return true;
        }

        // the polytope of the shifted face planes inside a box, as a mesh; clipEmpty if a plane left nothing
        DMesh3 clip_inset(Vector3d[] normals, double[] bases, double d, double maxCoord, double eps, out bool clipEmpty)
        {
            clipEmpty = false;
            var poly = ConvexPolyhedron.CreateBox(2 * maxCoord + 4 * d + 1);
            for (int step = 0; step < normals.Length; ++step) {
                if (is_cancelled())
                    return null;
                bool ok = poly.Clip(normals[step], bases[step] - d, eps);
                if (step == ConvexInsetFailClipAt) {
                    // (tests: a numerical failure of the cap loops, as Clip reports it: false with the faces gone, but not because every vertex was outside)
                    poly.Faces.Clear();
                    poly.LastClipAllOutside = false;
                    ok = false;
                }
                if (!ok) {
                    clipEmpty = poly.LastClipAllOutside;      // (else the cap loops failed numerically: not an empty inset)
                    return null;
                }
                // (welded after every plane: near an apex the rounded points of many planes differ by the noise of the input, and clipping them as distinct
                // vertices makes the cap loops inconsistent)
                weld_close_vertices(poly, ConvexInsetWeldFactor * d);
            }
            var dst = new DMesh3();
            if (!poly.EmitScaled(dst, Vector3d.Zero, 1.0, 0.0))
                return null;
            return dst;
        }

        // merges the used vertices of poly that lie within rho of an earlier one (a grid of cells of size rho, first come first served in index order) and drops the
        // faces that then have fewer than three distinct vertices
        static void weld_close_vertices(ConvexPolyhedron poly, double rho)
        {
            var used = poly.CollectUsedVertexIndices();
            var remap = new int[poly.Verts.Count];
            for (int i = 0; i < remap.Length; ++i) remap[i] = i;
            var grid = new Dictionary<(long, long, long), List<int>>();
            foreach (int v in used) {
                Vector3d p = poly.Verts[v];
                long cx = (long)Math.Floor(p.x / rho), cy = (long)Math.Floor(p.y / rho), cz = (long)Math.Floor(p.z / rho);
                int found = -1;
                for (int dx = -1; dx <= 1 && found < 0; ++dx)
                    for (int dy = -1; dy <= 1 && found < 0; ++dy)
                        for (int dz = -1; dz <= 1 && found < 0; ++dz)
                            if (grid.TryGetValue((cx + dx, cy + dy, cz + dz), out List<int> reps))
                                foreach (int r in reps)
                                    if ((poly.Verts[r] - p).LengthSquared <= rho * rho) { found = r; break; }
                if (found >= 0) {
                    remap[v] = found;
                } else {
                    if (!grid.TryGetValue((cx, cy, cz), out List<int> own))
                        grid[(cx, cy, cz)] = own = new List<int>();
                    own.Add(v);
                }
            }
            var faces = new List<List<int>>(poly.Faces.Count);
            foreach (var face in poly.Faces) {
                var f = new List<int>(face.Count);
                foreach (int v in face) {
                    int r = remap[v];
                    if (f.Count == 0 || f[f.Count - 1] != r)
                        f.Add(r);
                }
                while (f.Count > 1 && f[f.Count - 1] == f[0])
                    f.RemoveAt(f.Count - 1);
                if (f.Count >= 3)
                    faces.Add(f);
            }
            poly.Faces = faces;
        }

        // closed connected manifold sphere (V - E + F = 2) whose every face has all vertices on its inner side or its plane, by exact Orient3d; false if the test
        // would need more than budget (faces times vertices) predicates
        static bool is_convex_sphere(Vector3d[] workVerts, List<Index3i> tris, List<long> edgeKeys, Dictionary<long, List<HalfEdgeInc>> edgeInc,
            List<int>[] vertTris, long budget, double tolerance)
        {
            int nt = tris.Count, nv = workVerts.Length;
            int usedVerts = 0;
            for (int v = 0; v < nv; ++v)
                if (vertTris[v].Count > 0)
                    usedVerts++;
            if (usedVerts < 4 || (long)nt * usedVerts > budget)
                return false;
            // manifold: every edge has two faces that run opposite ways
            foreach (long key in edgeKeys) {
                var inc = edgeInc[key];
                if (inc.Count != 2 || !(inc[0].u == inc[1].v && inc[0].v == inc[1].u))
                    return false;
            }
            if (usedVerts - edgeKeys.Count + nt != 2)
                return false;
            // connected, over the edges
            var parent = new int[nt];
            for (int i = 0; i < nt; ++i) parent[i] = i;
            foreach (long key in edgeKeys)
                dsu_union(parent, edgeInc[key][0].tri, edgeInc[key][1].tri);
            int root = dsu_find(parent, 0);
            for (int i = 1; i < nt; ++i)
                if (dsu_find(parent, i) != root)
                    return false;
            // exact convexity: no vertex on the outer side of any face
            var used = new List<int>(usedVerts);
            for (int v = 0; v < nv; ++v)
                if (vertTris[v].Count > 0)
                    used.Add(v);
            for (int t = 0; t < nt; ++t) {
                Index3i f = tris[t];
                Vector3d a = workVerts[f.a], b = workVerts[f.b], c = workVerts[f.c];
                foreach (int v in used) {
                    if (v == f.a || v == f.b || v == f.c)
                        continue;
                    if (ExactPredicates.Orient3d(a, b, c, workVerts[v]) > 0) {
                        if (!(tolerance > 0))
                            return false;
                        // the distance of the vertex outside the face plane, from the unit normal; its rounding is at most 8 u |v - a| (the cross product, the length and the
                        // quotient, each a few ulps of the sizes involved, u = 2^-53), added to it so that a true distance above the tolerance is never accepted
                        Vector3d nn = (b - a).Cross(c - a);
                        double len = nn.Length;
                        Vector3d va = workVerts[v] - a;
                        if (!(len > 0) || nn.Dot(va) / len + 8 * 1.1102230246251565e-16 * va.Length > tolerance)
                            return false;
                    }
                }
            }
            return true;
        }

        // (#2062) set while the corner polyhedra are built: a rim vertex of a thin blade has no corner (thin_rim_corner_lost), only without the blade joins; then no octree cuboid may stand in its place
        bool thinRimCornerLost;
        // (#2363) a wedge of the last compute_in_work_frame has a tapered clip plane (WedgeClipPlan.Tapers): inputs that were refused before the taper; their result has to keep the narrower bound
        bool taperedWedges;
        const double MaxDistanceSlack = 1.05, MaxDistanceSlackTapered = 1.02;

        bool verify_result_distances(DMesh3 resWork, DMesh3 inputWork, List<(Vector3d a, Vector3d b)> boundaryEdges, double dWork)
        {
            VerifyHook?.Invoke(resWork, inputWork, dWork);
            if (verify_result_distances_core(resWork, inputWork, boundaryEdges, dWork, Mode, MiterLimit, Cancellation, out OffsetStatus errStatus, out string errMsg,
                taperedWedges ? MaxDistanceSlackTapered : MaxDistanceSlack))
                return true;
            fail(errStatus, errMsg);
            return false;
        }

        internal static bool verify_result_distances_core(DMesh3 resWork, DMesh3 inputWork, List<(Vector3d a, Vector3d b)> boundaryEdges,
            double dWork, OffsetModes mode, double miterLimit, CancellationToken cancellation, out OffsetStatus errStatus, out string errMsg,
            double maxSlack = MaxDistanceSlack)
        {
            errStatus = OffsetStatus.Success;
            errMsg = "";
            var inputTree = new DMeshAABBTree3(inputWork, autoBuild: true);
            SegmentBvh bndBvh = (mode == OffsetModes.DoubleSided && boundaryEdges != null && boundaryEdges.Count > 0)
                ? new SegmentBvh(boundaryEdges)
                : null;
            double maxFactor = miterLimit * Math.Sqrt(3.0) * maxSlack;
            // #2740: a notch at 0.93 d passed 0.90 d. One rounding repair may move a vertex by 0.05 d (MaxDisplacement), and real
            // results at d = 1e-4 of the diagonal lie at 0.97 d, so 0.99 d refused them. A vertex that two repairs in a row moved
            // below 0.95 d is refused
            double minFactor = 0.95;
            double rimFactor = 1.10;

            foreach (int vid in resWork.VertexIndices()) {
                if (cancellation.IsCancellationRequested) {
                    errStatus = OffsetStatus.Cancelled;
                    errMsg = "cancelled during result distance verification";
                    return false;
                }
                Vector3d v = resWork.GetVertex(vid);
                if (!v.IsFinite) {
                    errStatus = OffsetStatus.Failed;
                    errMsg = "result contains a non-finite vertex coordinate";
                    return false;
                }
                double coordScale = Math.Max(1.0, max_abs(v));
                double ulpSlack = ExactPoint3.ScaleB(1.0, pow2_exp(coordScale) - 46); // 64 * ulp(coordScale)
                double maxAllowed = maxFactor * dWork + ulpSlack;
                double minAllowed = minFactor * dWork - ulpSlack;

                int nearestTid = inputTree.FindNearestTriangleByClosestPoint(v, out double dist);
                if (nearestTid == DMesh3.InvalidID || !MathUtil.IsFinite(dist) || dist == double.MaxValue) {
                    errStatus = OffsetStatus.Failed;
                    errMsg = "failed to verify result vertex distance against input";
                    return false;
                }
                if (dist > maxAllowed) {
                    errStatus = OffsetStatus.Failed;
                    errMsg = string.Format(System.Globalization.CultureInfo.InvariantCulture,
                        "result vertex distance ({0:G4}*d) exceeds mitered offset bound ({1:G4}*d)",
                        dist / dWork, maxFactor);
                    return false;
                }
                if (dist < minAllowed) {
                    // In DoubleSided mode, flat boundary-rim cap walls legitimately contain vertices at distance [0, d]
                    // from the sheet along its open boundary edges.
                    if (bndBvh != null) {
                        double bndDist = Math.Sqrt(Math.Max(0.0, bndBvh.MinDistanceSquared(v)));
                        if (bndDist <= rimFactor * dWork + ulpSlack)
                            continue;
                    }
                    errStatus = OffsetStatus.Failed;
                    errMsg = string.Format(System.Globalization.CultureInfo.InvariantCulture,
                        "result vertex distance ({0:G4}*d) is below offset distance bound ({1:G4}*d)",
                        dist / dWork, minFactor);
                    return false;
                }
            }
            return true;
        }

        // ---- Geometry & topology helpers ----

        internal struct HalfEdgeInc
        {
            public int tri, u, v, opp;
        }

        struct NonManifoldSector
        {
            public int uRef, vRef, triA, triB, oppA;
            public bool isExterior;
            // a material sector of less than pi between two faces of one solid (Outward mode): the convex edge of that solid alone
            public bool ownConvex;
        }

        internal struct ConvexEdgeInfo
        {
            public int triA, triB;
            public int endU, endV;       // (the two vertices of the edge)
            public (Vector3d n, double rhs)? bevel;
            public (Vector3d nA, Vector3d nB)? partnerNormals;
            public Vector3d[] profileWorkOffsets;
            public bool wasEndpointClipped;
            /// <summary> the wedge's end-cap points in work coordinates at each end (set with <see cref="PatchPlanes"/>), null: vertex + <see cref="profileWorkOffsets"/> </summary>
            public WedgeEnds ends;

            /// <summary> the end-cap polygon of the wedge at vertex <paramref name="v"/> (position <paramref name="vPos"/>) in work coordinates, as the wedge emitted it </summary>
            public Vector3d[] WorkPointsAt(int v, Vector3d vPos)
            {
                if (ends != null)
                    return ends.IdA == v ? ends.AtA : ends.AtB;
                var pts = new Vector3d[profileWorkOffsets.Length];
                for (int i = 0; i < pts.Length; ++i) pts[i] = vPos + profileWorkOffsets[i];
                return pts;
            }
        }

        /// <summary> the end-cap points of one edge wedge, absolute work coordinates: <see cref="AtA"/> at the vertex <see cref="IdA"/>, <see cref="AtB"/> at <see cref="IdB"/> </summary>
        internal sealed class WedgeEnds
        {
            public int IdA, IdB;
            public Vector3d[] AtA, AtB;
        }

        /// <summary> Internal switch for the per-plane face rule (<see cref="PatchPlanes"/>, #2363). Enabled by default; false restores the former offsets (a vertex plus d times the normal) for A/B tests. </summary>
        internal bool PerPlaneFacesEnabled = true;
        /// <summary>
        /// (#2979) After an endpoint clip the new points of a wedge wall are rounded copies on the wall plane, so the wall can tilt by less than an ulp about the hinge (the input edge) against the unclipped
        /// wall of the adjacent face prism, which is the same plane. Tilted outwards, the wall leaves a hair-thin void between the two that the exact union keeps (a result vertex at 0.03 d from the input).
        /// With this switch each new point of a wall is moved, by ulps along the wall normal and away from the wedge, until the exact orientation test puts it on or behind all four triangle planes of the prism wall quad (the quad
        /// is not planar to the last bit and either diagonal is possible). The wall then overlaps the prism, inside the union, and cannot leave a void. Off: the points stay as clipped.
        /// Two limits. A point on the hinge (on both walls) can be moved below the input surface; that is inside the union only because the work mesh (the input) is part of it. A point that also lies on a clip face
        /// can leave the clip plane by up to the move cap (4e-9 of the wall length times the sine of the angle between the move and the plane): the move is along the wall normal only, the clip face is not rechecked.
        /// </summary>
        internal static bool WedgeWallBehindPrismEnabled = true;

        internal static void put_clipped_wall_points_behind_prism_walls(ConvexPolyhedron poly, Vector3d[] ptsA, Vector3d[] ptsB, int k, WedgeClipBook book = null)
        {
            // the two walls of the wedge: the triangle planes of each prism wall quad (either diagonal), the unit normal pointing away from the wedge and the exact side of the wedge
            var wallP = new Vector3d[2][];
            var wallRef = new int[2][];
            var wallDir = new Vector3d[2];
            var wallNrm = new Vector3d[2];
            var wallLen = new double[2];
            for (int w = 0; w < 2; ++w) {
                int o = w == 0 ? 1 : k - 1, r = w == 0 ? k - 1 : 1;
                Vector3d p0 = ptsA[0], p1 = ptsB[0], p2 = ptsB[o], p3 = ptsA[o], refPt = ptsA[r];
                Vector3d nrm = (p1 - p0).Cross(p3 - p0);
                double nl = nrm.Length, len = Math.Max((p1 - p0).Length, (p3 - p0).Length);
                if (!(nl > 0) || !(len > 0))
                    return;
                nrm /= nl;
                wallP[w] = new[] { p0, p1, p2, p3 };
                wallNrm[w] = nrm;
                wallLen[w] = len;
                // (the wedge lies on the side of refPt; behind the prism wall is the other side)
                wallDir[w] = nrm.Dot(refPt - p0) > 0 ? -nrm : nrm;
                wallRef[w] = new[] {
                    ExactPredicates.Orient3d(p0, p1, p2, refPt), ExactPredicates.Orient3d(p0, p2, p3, refPt),
                    ExactPredicates.Orient3d(p0, p1, p3, refPt), ExactPredicates.Orient3d(p1, p2, p3, refPt) };
            }
            for (int vi = 0; vi < poly.Verts.Count; ++vi) {
                Vector3d q = poly.Verts[vi];
                bool original = false;
                for (int i = 0; i < k && !original; ++i)
                    original = q == ptsA[i] || q == ptsB[i];
                if (original)
                    continue;
                // (collinear wedges share an end cap and get the same clip planes, so the same split point; the point is nudged once, for the first wedge that meets it, and every later wedge
                // takes that result as it is, so that the shared cap still cancels bit for bit, #2051 / #2579. Limit: the result is behind the first wedge's wall, a later wedge whose wall
                // would need a further move keeps the first wedge's point, the same hinge tilt as without the nudge, only within the move cap)
                var key = (BitConverter.DoubleToInt64Bits(q.x + 0.0), BitConverter.DoubleToInt64Bits(q.y + 0.0), BitConverter.DoubleToInt64Bits(q.z + 0.0));
                if (book != null && book.NudgeMap.TryGetValue(key, out Vector3d shared)) {
                    poly.Verts[vi] = shared;
                    continue;
                }
                // the walls this new point lies on (a point of the edge between the two walls lies on both and has to be behind both)
                bool onWall0 = Math.Abs(wallNrm[0].Dot(q - wallP[0][0])) <= 1e-9 * wallLen[0];
                bool onWall1 = Math.Abs(wallNrm[1].Dot(q - wallP[1][0])) <= 1e-9 * wallLen[1];
                if (!onWall0 && !onWall1)
                    continue;
                Vector3d dir = (onWall0 ? wallDir[0] : Vector3d.Zero) + (onWall1 ? wallDir[1] : Vector3d.Zero);
                double dl = dir.Length;
                if (!(dl > 0))
                    continue;
                dir /= dl;
                double step = Math.Max(Math.Max(Math.Abs(q.x), Math.Abs(q.y)), Math.Abs(q.z)) * 1.1102230246251565e-16;
                Vector3d moved = q;
                bool ok = false;
                for (int it = 0; it < 80 && !ok; ++it) {
                    ok = true;
                    for (int w = 0; w < 2 && ok; ++w) {
                        if (w == 0 ? !onWall0 : !onWall1)
                            continue;
                        var P = wallP[w];
                        ok = !(wallRef[w][0] != 0 && ExactPredicates.Orient3d(P[0], P[1], P[2], moved) == wallRef[w][0])
                            && !(wallRef[w][1] != 0 && ExactPredicates.Orient3d(P[0], P[2], P[3], moved) == wallRef[w][1])
                            && !(wallRef[w][2] != 0 && ExactPredicates.Orient3d(P[0], P[1], P[3], moved) == wallRef[w][2])
                            && !(wallRef[w][3] != 0 && ExactPredicates.Orient3d(P[1], P[2], P[3], moved) == wallRef[w][3]);
                    }
                    if (!ok) {
                        moved += step * dir;
                        step *= 1.5;
                        // (a point is only within 1e-9 of the wall length of the plane; a move beyond a few times that is not a tilt of the rounding, leave the point as clipped)
                        if ((moved - q).Length > 4e-9 * Math.Max(wallLen[0], wallLen[1])) {
                            ok = false;
                            break;
                        }
                    }
                }
                if (!ok)
                    moved = q;
                else
                    poly.Verts[vi] = moved;
                if (book != null)
                    book.NudgeMap[key] = moved;
            }
        }

        /// <summary> Probe switch (#2363, default off): the miter apex of a wedge whose two faces differ in shift (<c>shiftedA != shiftedB</c>) is moved onto both planes the wedge uses, as for <c>shiftedA &amp;&amp; shiftedB</c>. </summary>
        internal static bool WedgeApexShiftConsistentEnabled = false;
        /// <summary> Probe switch (#2363, default off): the legacy convex corner polyhedron is clipped in the absolute work frame (the plane rhs of a shifted patch exact there), as the wedges are, instead of the normalized frame. </summary>
        internal static bool CornerAbsoluteFrameEnabled = false;
        /// <summary> Default on (#2764): the work mesh is renumbered by coordinates (vertices by their coordinates, each triangle rotated to start at its lowest vertex, triangles sorted) before anything is built, so that the result does not depend on the order of the input vertices and triangles or on the rotation of a triangle's vertex list. <c>false</c> keeps the caller's order (the results of earlier versions, which can succeed or refuse with the order). Not combined with face provenance. </summary>
        public bool CanonicalInputOrderEnabled = true;

        /// <summary>
        /// One shifted plane per offset plane (#2363, the per-plane face rule): the faces of a patch of nearly coplanar faces share one canonical normal, but their
        /// vertices n . v differ by the rounding of the input (up to about 1e-14 relative). Prism caps, wedge face points and corner planes that each used
        /// <c>v + d n</c> therefore lay on slightly different planes, and the exact boolean kept the gaps between them as membrane slivers. Here the offset plane of a patch is
        /// <c>n . x = c</c> with c the largest n . v of the patch plus d (the smallest minus d inward), and every emitter puts its point of that plane at
        /// <c>p + (c - n . p) n</c>, one function of the point and the plane, so the primitives read the same bits. Patches that share a vertex and have bit-equal canonical normals lie in one
        /// plane (as <see cref="is_same_offset_plane"/> already treats them) and share one c.
        /// </summary>
        internal sealed class PatchPlanes
        {
            readonly int[] root;
            readonly double[] cMax, cMin;
            readonly bool[] active;

            internal PatchPlanes(int nt, Vector3d[] workVerts, List<Index3i> tris, bool[] faceValid, Vector3d[] faceNormal, int[] patchId, List<int>[] vertTris, double d, bool enabled, bool[] mixedVert = null)
            {
                int np = 0;
                for (int t = 0; t < nt; ++t) if (patchId[t] + 1 > np) np = patchId[t] + 1;
                root = new int[np];
                for (int i = 0; i < np; ++i) root[i] = i;
                int find(int x) { while (root[x] != x) { root[x] = root[root[x]]; x = root[x]; } return x; }
                // patches that meet in a vertex with bit-equal normals are one plane
                if (vertTris != null) {
                    for (int v = 0; v < vertTris.Length; ++v) {
                        var list = vertTris[v];
                        if (list == null) continue;
                        for (int i = 0; i < list.Count; ++i) {
                            int ti = list[i];
                            if (!faceValid[ti] || patchId[ti] < 0) continue;
                            for (int j = i + 1; j < list.Count; ++j) {
                                int tj = list[j];
                                if (!faceValid[tj] || patchId[tj] < 0 || patchId[tj] == patchId[ti]) continue;
                                if (faceNormal[ti].x == faceNormal[tj].x && faceNormal[ti].y == faceNormal[tj].y && faceNormal[ti].z == faceNormal[tj].z) {
                                    int ra = find(patchId[ti]), rb = find(patchId[tj]);
                                    if (ra != rb) { if (ra < rb) root[rb] = ra; else root[ra] = rb; }
                                }
                            }
                        }
                    }
                }
                for (int i = 0; i < np; ++i) root[i] = find(i);
                cMax = new double[np]; cMin = new double[np]; active = new bool[np];
                var faceCount = new int[np];
                for (int i = 0; i < np; ++i) { cMax[i] = double.NegativeInfinity; cMin[i] = double.PositiveInfinity; }
                for (int t = 0; t < nt; ++t) {
                    if (!faceValid[t] || patchId[t] < 0) continue;
                    Index3i f = tris[t]; Vector3d n = faceNormal[t]; int r = root[patchId[t]];
                    faceCount[r]++;
                    for (int k = 0; k < 3; ++k) {
                        double h = n.Dot(workVerts[f[k]]);
                        if (h > cMax[r]) cMax[r] = h;
                        if (h < cMin[r]) cMin[r] = h;
                    }
                }
                // The rule applies to a plane whose vertices disagree on it (spread > 0: the rounding of the input) and only by that rounding (spread <= 1e-3 d): a plane on which
                // every vertex has the same n . v keeps v + d n exactly as before, and a bulged patch (a patch is nearly, not exactly, coplanar) keeps the offsets it always had.
                var touchesMixed = new bool[np];
                if (mixedVert != null) {
                    for (int t = 0; t < nt; ++t) {
                        if (!faceValid[t] || patchId[t] < 0) continue;
                        Index3i f = tris[t];
                        if (mixedVert[f.a] || mixedVert[f.b] || mixedVert[f.c]) touchesMixed[root[patchId[t]]] = true;
                    }
                }
                for (int i = 0; i < np; ++i)
                    active[i] = enabled && (mixedVert == null || touchesMixed[i]) && root[i] == i && faceCount[i] > 0 && cMax[i] - cMin[i] > 0.0 && cMax[i] - cMin[i] <= 1e-3 * d;
            }

            /// <summary> whether the plane of the patch <paramref name="pid"/> is shifted (its vertices disagree on the plane by the rounding of the input, and by no more) </summary>
            internal bool Has(int pid) { return pid >= 0 && pid < root.Length && active[root[pid]]; }
            internal double Spread(int pid) { return pid >= 0 && pid < root.Length ? cMax[root[pid]] - cMin[root[pid]] : 0.0; }

            /// <summary> the plane constant n . x = c of the offset plane of the patch, side +1 outward, -1 inward, for the canonical (outward) normal of the patch </summary>
            internal double C(int pid, double side, double d)
            {
                int r = root[pid];
                return side > 0 ? cMax[r] + d : cMin[r] - d;
            }

            /// <summary> the point of the offset plane of the patch that lies along the normal of <paramref name="p"/> </summary>
            internal Vector3d Shift(Vector3d p, Vector3d nFace, int pid, double side, double d)
            {
                return p + (C(pid, side, d) - nFace.Dot(p)) * nFace;
            }

            /// <summary> the right-hand side, in units of d, of the plane of the patch in the local frame at vPos (the plane side * nFace . (x - vPos) &lt;= rhs * d) </summary>
            internal double CornerRhs(Vector3d vPos, Vector3d nFace, int pid, double side, double d)
            {
                return side * (C(pid, side, d) - nFace.Dot(vPos)) / d;
            }
        }

        static Vector3d canon_pos(Vector3d p)
        {
            return new Vector3d(p.x + 0.0, p.y + 0.0, p.z + 0.0);
        }

        static double max_abs(Vector3d v)
        {
            return Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
        }

        static double max_abs_coord(AxisAlignedBox3d b)
        {
            return Math.Max(max_abs(b.Min), max_abs(b.Max));
        }

        static int extreme_world_shift(DMesh3 mesh)
        {
            double maxC = 0;
            foreach (int vid in mesh.VertexIndices())
                maxC = Math.Max(maxC, max_abs(mesh.GetVertex(vid)));
            if (!(maxC > 0) || !MathUtil.IsFinite(maxC))
                return 0;
            int e = pow2_exp(maxC);
            return Math.Abs(e) > 100 ? e : 0;
        }

        static bool scale_mesh_inplace(DMesh3 mesh, int exp)
        {
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d p = scale_vec(mesh.GetVertex(vid), exp);
                if (!MathUtil.IsFinite(p.x) || !MathUtil.IsFinite(p.y) || !MathUtil.IsFinite(p.z))
                    return false;
                mesh.SetVertex(vid, p);
            }
            return true;
        }

        static Dictionary<int, int> build_point_ids(DMesh3 mesh)
        {
            var posToId = new Dictionary<Vector3d, int>(mesh.VertexCount);
            var vidToPid = new Dictionary<int, int>(mesh.VertexCount);
            int nextPid = 0;
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d p = canon_pos(mesh.GetVertex(vid));
                if (!posToId.TryGetValue(p, out int pid)) {
                    pid = nextPid++;
                    posToId[p] = pid;
                }
                vidToPid[vid] = pid;
            }
            return vidToPid;
        }

        static bool has_new_false_contact(DMesh3 mesh, Dictionary<int, int> prePointIds)
        {
            var posToPid = new Dictionary<Vector3d, int>(mesh.VertexCount);
            foreach (int vid in mesh.VertexIndices()) {
                if (!prePointIds.TryGetValue(vid, out int pid))
                    continue;
                Vector3d p = canon_pos(mesh.GetVertex(vid));
                if (posToPid.TryGetValue(p, out int firstPid)) {
                    if (firstPid != pid)
                        return true;
                } else {
                    posToPid[p] = pid;
                }
            }
            return false;
        }

        internal static bool is_pure_contacts_only(DMesh3 mesh, string reason, int pairCap = SolidBooleanPipeline.FinalCheckPairCap)
        {
            if (reason != "self-intersections")
                return false;
            if (!ExactMeshBoolean.IsWindingClosed(mesh))
                return false;
            if (MeshRepairMetrics.SelfIntersectionsAtMost(mesh, pairCap) > pairCap)
                return false;
            return SolidBooleanPipeline.CrossingTrianglesOfAll(mesh).Count == 0;
        }

        // d / the input's diagonal in the work frame (the same ratio as in the world), set before the booleans, for the refusal message; NaN before it
        double offsetRatio = double.NaN;

        // The final check's reason, with the cause when the offset is small (#2145): below 1e-4 of the diagonal the rounding keeps triangles down to
        // c d^2 (rounding_degenerate_area), and what the coplanar cleanup cannot merge is refused here: the slivers of an acute part's offset, or of a
        // rotated input whose faces are planar only up to rounding, or a small closed component that the fallback's repair kept.
        string with_small_offset_cause(string reason)
        {
            if (reason != "degenerate triangles" || !(offsetRatio < SmallOffsetLimit))
                return reason;
            string ratio = offsetRatio.ToString("G3", System.Globalization.CultureInfo.InvariantCulture);
            if (!SimplifyFlatRegions)
                return reason + " (the offset distance is " + ratio + " of the diagonal; with SimplifyFlatRegions = false a small offset keeps its strips of width d,"
                    + " which can be below the degenerate area of 1e-12 diagonal^2; see the limits in the offsets guide, #2145)";
            return reason + " (the offset distance is " + ratio + " of the diagonal; at such a small distance the likely cause is the offset of an acute part,"
                + " or of faces that are planar only up to rounding as in a rotated input, which keeps slivers below the degenerate area of 1e-12 diagonal^2,"
                + " or a small closed component of the result; see the limits in the offsets guide, #2145)";
        }

        /// <summary>
        /// The area below which the rounding repair of the offset's exact booleans calls a triangle degenerate, relative to the squared diagonal
        /// (<see cref="ExactMeshBoolean.RoundingDegenerateArea"/>): min(1e-12, c (d/diag)^2) with c = <see cref="SmallOffsetDegenerateAreaFactor"/> (#2145).
        /// </summary>
        /// <remarks>
        /// The exact union of a small offset holds strips of width d and corner triangles of size d x d. Below d of about 1.4e-6 diag their area falls under the
        /// repair's default 1e-12 diag^2, and the repair collapses them as degenerate. That destroys the offset geometry, so a box refused every d below
        /// about 1.8e-6 diag. Scaling the threshold with d^2 keeps every triangle with an area of at least c d^2 out of the repair: a d x d corner has
        /// d^2/2, four decades above it.
        /// After the boolean, the coplanar cleanup (<see cref="SimplifyFlatRegions"/>, #2080 and #2178) merges the strips into their neighbouring faces. The final check
        /// (<see cref="MeshRobustRepair.NotCleanReason"/>) keeps its 1e-12, so a result is never called clean with a triangle that check rejects. An
        /// acute part, whose offset has slivers of a width far below d that the cleanup cannot merge, is still refused there, with the cause in
        /// <see cref="Error"/>.
        /// It is used only as a fallback (Compute): the booleans run with the default 1e-12 first, and only when one of them refuses with
        /// RoundingNotClean at d below SmallOffsetLimit = 1e-4 of the input's diagonal, Compute runs once more with this value. So every result the default run gives is unchanged, bit for bit; only those refusals
        /// change (the lowered value alone fragments some results that the default run gives cleanly, and the cleanup then reverts: a box with a
        /// separate tiny box at d = 1e-5 diag gave 138 + 134 triangles instead of 12 + 12).
        /// The min() keeps the default for every d above 1e-4 diag (1e-4 (d/diag)^2 >= 1e-12).
        /// Below it the repair's other area guards scale with the same value (MeshRoundingRepair: tiny components below 1e4 DegenerateArea diag^2 are
        /// removed), so a small closed component of the exact result that the repair removed before is kept, and is then judged by the final check.
        /// It does not change whether ExactMeshBoolean takes an input as thin or tiny (KeepWhenEmptied, judged at 1e-12).
        /// c = 1e-4 was measured on a box, a needle tet, a sliver tet, a five-pointed star prism and a thin one.
        /// With 1e-2 the repair still collapses the acute parts' corner triangles, so they keep the old limits: the star is refused in the boolean
        /// below 1.8e-5 of its diagonal, against 5.6e-6 with 1e-4. 1e-6 gives the same limits as 1e-4, except on the sliver tet (1e-6 against 1.8e-5).
        /// Limits with 1e-4, in d / diagonal, the same at the origin and at UTM coordinates:
        /// - box: 1e-9, or the world floor of 1024 ulp;
        /// - needle: 3.2e-6;
        /// - star: 5.6e-6;
        /// - thin star: 1.8e-5 (1e-5 at UTM).
        /// </remarks>
        internal static double rounding_degenerate_area(double dWork, double diagWork)
        {
            if (!(diagWork > 0) || !MathUtil.IsFinite(diagWork))
                return CleanDegenerateArea;
            double r = dWork / diagWork;
            return Math.Min(CleanDegenerateArea, SmallOffsetDegenerateAreaFactor * r * r);
        }

        /// <summary> The degenerate area of <see cref="MeshRobustRepair.NotCleanReason"/> and the default of <see cref="MeshRoundingRepair.DegenerateArea"/>. </summary>
        const double CleanDegenerateArea = 1e-12;

        /// <summary> The factor c of <see cref="rounding_degenerate_area"/> (#2145). </summary>
        internal const double SmallOffsetDegenerateAreaFactor = 1e-4;

        static double safe_diag(AxisAlignedBox3d b)
        {
            double wx = b.Width, wy = b.Height, wz = b.Depth;
            double m = Math.Max(wx, Math.Max(wy, wz));
            if (!(m > 0) || !MathUtil.IsFinite(m))
                return 0.0;
            double rx = wx / m, ry = wy / m, rz = wz / m;
            return m * Math.Sqrt(rx * rx + ry * ry + rz * rz);
        }

        static void extract_welded_work_mesh(DMesh3 mesh, out Vector3d[] verts, out List<Index3i> tris)
        {
            var posToIdx = new Dictionary<Vector3d, int>(mesh.VertexCount);
            var vertList = new List<Vector3d>(mesh.VertexCount);
            tris = new List<Index3i>(mesh.TriangleCount);
            AxisAlignedBox3d dummy = AxisAlignedBox3d.Empty;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(t.a), b = mesh.GetVertex(t.b), c = mesh.GetVertex(t.c);
                if (!a.IsFinite || !b.IsFinite || !c.IsFinite)
                    continue;
                if (a == b || b == c || c == a)
                    continue;
                int ia = map_vert_pos(a, posToIdx, vertList, ref dummy);
                int ib = map_vert_pos(b, posToIdx, vertList, ref dummy);
                int ic = map_vert_pos(c, posToIdx, vertList, ref dummy);
                if (ia != ib && ib != ic && ic != ia)
                    tris.Add(new Index3i(ia, ib, ic));
            }
            verts = vertList.ToArray();
        }

        /// <summary>
        /// Splits an input mesh into its winding-closed edge-connected components (kept as solid) and its open
        /// components (to be thickened by DoubleSided MeshMiteredOffset). Welds by exact canonical position so
        /// unwelded STL soups separate cleanly.
        /// </summary>
        internal static void SplitClosedAndOpenComponents(DMesh3 input, out DMesh3 closedPart, out DMesh3 openPart)
        {
            closedPart = new DMesh3();
            openPart = new DMesh3();
            if (input == null || input.TriangleCount == 0)
                return;

            var posToIdx = new Dictionary<Vector3d, int>(input.VertexCount);
            var verts = new List<Vector3d>(input.VertexCount);
            var triVerts = new List<Index3i>(input.TriangleCount);
            var edgeTris = new Dictionary<long, List<int>>(PairKeys.Comparer);
            AxisAlignedBox3d dummy = AxisAlignedBox3d.Empty;

            foreach (int tid in input.TriangleIndices()) {
                Index3i t = input.GetTriangle(tid);
                Vector3d a = input.GetVertex(t.a), b = input.GetVertex(t.b), c = input.GetVertex(t.c);
                if (!a.IsFinite || !b.IsFinite || !c.IsFinite || a == b || b == c || c == a) {
                    append_raw_triangle(openPart, a, b, c);
                    continue;
                }
                int ia = map_vert_pos(a, posToIdx, verts, ref dummy);
                int ib = map_vert_pos(b, posToIdx, verts, ref dummy);
                int ic = map_vert_pos(c, posToIdx, verts, ref dummy);
                if (ia == ib || ib == ic || ic == ia) {
                    append_raw_triangle(openPart, a, b, c);
                    continue;
                }
                int idx = triVerts.Count;
                triVerts.Add(new Index3i(ia, ib, ic));
                add_edge_tri(edgeTris, ia, ib, idx);
                add_edge_tri(edgeTris, ib, ic, idx);
                add_edge_tri(edgeTris, ic, ia, idx);
            }

            int nt = triVerts.Count;
            if (nt == 0)
                return;

            var vertArr = verts.ToArray();
            var visited = new bool[nt];
            var queue = new Queue<int>();
            var comp = new List<int>();

            for (int seed = 0; seed < nt; ++seed) {
                if (visited[seed]) continue;
                comp.Clear();
                visited[seed] = true;
                queue.Enqueue(seed);
                while (queue.Count > 0) {
                    int cur = queue.Dequeue();
                    comp.Add(cur);
                    Index3i f = triVerts[cur];
                    enqueue_edge_neighbors(edgeTris, f.a, f.b, visited, queue);
                    enqueue_edge_neighbors(edgeTris, f.b, f.c, visited, queue);
                    enqueue_edge_neighbors(edgeTris, f.c, f.a, visited, queue);
                }

                var compMesh = new DMesh3();
                var localMap = new Dictionary<int, int>();
                for (int k = 0; k < comp.Count; ++k) {
                    Index3i f = triVerts[comp[k]];
                    int la = map_local_vert(compMesh, localMap, f.a, vertArr[f.a]);
                    int lb = map_local_vert(compMesh, localMap, f.b, vertArr[f.b]);
                    int lc = map_local_vert(compMesh, localMap, f.c, vertArr[f.c]);
                    if (compMesh.AppendTriangle(la, lb, lc) < 0)
                        append_raw_triangle(compMesh, vertArr[f.a], vertArr[f.b], vertArr[f.c]);
                }

                DMesh3 target = ExactMeshBoolean.IsWindingClosed(compMesh) ? closedPart : openPart;
                append_mesh_preserving_all(target, compMesh);
            }
        }

        internal static DMesh3 CombinePreservingAll(DMesh3 a, DMesh3 b)
        {
            var res = new DMesh3();
            if (a != null && a.TriangleCount > 0)
                append_mesh_preserving_all(res, a);
            if (b != null && b.TriangleCount > 0)
                append_mesh_preserving_all(res, b);
            return res;
        }

        static void add_edge_tri(Dictionary<long, List<int>> edgeTris, int u, int v, int tri)
        {
            long key = edge_key(u, v);
            if (!edgeTris.TryGetValue(key, out var list)) {
                list = new List<int>(2);
                edgeTris[key] = list;
            }
            list.Add(tri);
        }

        static void enqueue_edge_neighbors(Dictionary<long, List<int>> edgeTris, int u, int v, bool[] visited, Queue<int> queue)
        {
            if (!edgeTris.TryGetValue(edge_key(u, v), out var list))
                return;
            for (int i = 0; i < list.Count; ++i) {
                int nb = list[i];
                if (!visited[nb]) {
                    visited[nb] = true;
                    queue.Enqueue(nb);
                }
            }
        }

        static int map_local_vert(DMesh3 dst, Dictionary<int, int> map, int key, Vector3d pos)
        {
            if (!map.TryGetValue(key, out int id)) {
                id = dst.AppendVertex(pos);
                map[key] = id;
            }
            return id;
        }

        static void append_raw_triangle(DMesh3 dst, Vector3d a, Vector3d b, Vector3d c)
        {
            int va = dst.AppendVertex(a);
            int vb = dst.AppendVertex(b);
            int vc = dst.AppendVertex(c);
            dst.AppendTriangle(va, vb, vc);
        }

        static void append_mesh_preserving_all(DMesh3 dst, DMesh3 src)
        {
            var vmap = new Dictionary<int, int>(src.VertexCount);
            foreach (int vid in src.VertexIndices())
                vmap[vid] = dst.AppendVertex(src.GetVertex(vid));
            foreach (int tid in src.TriangleIndices()) {
                Index3i t = src.GetTriangle(tid);
                if (dst.AppendTriangle(vmap[t.a], vmap[t.b], vmap[t.c]) < 0)
                    append_raw_triangle(dst, src.GetVertex(t.a), src.GetVertex(t.b), src.GetVertex(t.c));
            }
        }

        sealed class SegmentBvh
        {
            struct Node
            {
                public AxisAlignedBox3d Bounds;
                public int Left, Right, Start, Count;
            }

            readonly (Vector3d a, Vector3d b)[] segs;
            readonly List<Node> nodes;

            public SegmentBvh(List<(Vector3d a, Vector3d b)> segments)
            {
                segs = segments.ToArray();
                nodes = new List<Node>(Math.Max(1, segs.Length * 2));
                if (segs.Length > 0)
                    build(0, segs.Length);
            }

            int build(int start, int count)
            {
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                for (int i = start; i < start + count; ++i) {
                    box.Contain(segs[i].a);
                    box.Contain(segs[i].b);
                }
                int idx = nodes.Count;
                nodes.Add(new Node { Bounds = box, Left = -1, Right = -1, Start = start, Count = count });
                if (count <= 8)
                    return idx;

                int axis = 0;
                double wx = box.Width, wy = box.Height, wz = box.Depth;
                if (wy > wx && wy >= wz) axis = 1;
                else if (wz > wx && wz > wy) axis = 2;

                Array.Sort(segs, start, count, Comparer<(Vector3d a, Vector3d b)>.Create((s1, s2) => {
                    double m1 = axis == 0 ? s1.a.x + s1.b.x : (axis == 1 ? s1.a.y + s1.b.y : s1.a.z + s1.b.z);
                    double m2 = axis == 0 ? s2.a.x + s2.b.x : (axis == 1 ? s2.a.y + s2.b.y : s2.a.z + s2.b.z);
                    int cmp = m1.CompareTo(m2);
                    if (cmp != 0) return cmp;
                    cmp = s1.a.x.CompareTo(s2.a.x); if (cmp != 0) return cmp;
                    cmp = s1.a.y.CompareTo(s2.a.y); if (cmp != 0) return cmp;
                    cmp = s1.a.z.CompareTo(s2.a.z); if (cmp != 0) return cmp;
                    cmp = s1.b.x.CompareTo(s2.b.x); if (cmp != 0) return cmp;
                    cmp = s1.b.y.CompareTo(s2.b.y); if (cmp != 0) return cmp;
                    return s1.b.z.CompareTo(s2.b.z);
                }));
                int mid = count / 2;
                int left = build(start, mid);
                int right = build(start + mid, count - mid);
                nodes[idx] = new Node { Bounds = box, Left = left, Right = right, Start = start, Count = 0 };
                return idx;
            }

            public double MinDistanceSquared(Vector3d p)
            {
                if (nodes.Count == 0)
                    return double.PositiveInfinity;
                double best = double.PositiveInfinity;
                query(0, p, ref best);
                return best;
            }

            void query(int nodeIdx, Vector3d p, ref double best)
            {
                Node n = nodes[nodeIdx];
                if (box_dist_sq(n.Bounds, p) >= best)
                    return;
                if (n.Count > 0) {
                    for (int i = n.Start; i < n.Start + n.Count; ++i) {
                        double d2 = seg_dist_sq(segs[i].a, segs[i].b, p);
                        if (d2 < best) best = d2;
                    }
                    return;
                }
                double dL = box_dist_sq(nodes[n.Left].Bounds, p);
                double dR = box_dist_sq(nodes[n.Right].Bounds, p);
                if (dL <= dR) {
                    if (dL < best) query(n.Left, p, ref best);
                    if (dR < best) query(n.Right, p, ref best);
                } else {
                    if (dR < best) query(n.Right, p, ref best);
                    if (dL < best) query(n.Left, p, ref best);
                }
            }

            static double box_dist_sq(AxisAlignedBox3d b, Vector3d p)
            {
                double dx = p.x < b.Min.x ? b.Min.x - p.x : (p.x > b.Max.x ? p.x - b.Max.x : 0.0);
                double dy = p.y < b.Min.y ? b.Min.y - p.y : (p.y > b.Max.y ? p.y - b.Max.y : 0.0);
                double dz = p.z < b.Min.z ? b.Min.z - p.z : (p.z > b.Max.z ? p.z - b.Max.z : 0.0);
                return dx * dx + dy * dy + dz * dz;
            }

            static double seg_dist_sq(Vector3d a, Vector3d b, Vector3d p)
            {
                Vector3d ab = b - a;
                double ab2 = ab.LengthSquared;
                if (!(ab2 > 0))
                    return (p - a).LengthSquared;
                double t = MathUtil.Clamp((p - a).Dot(ab) / ab2, 0.0, 1.0);
                Vector3d proj = a + t * ab;
                return (p - proj).LengthSquared;
            }
        }

        static int count_contacts(DMesh3 mesh)
        {
            var seen = new Dictionary<Vector3d, int>(mesh.VertexCount);
            int contacts = 0;
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d p = canon_pos(mesh.GetVertex(vid));
                if (seen.TryGetValue(p, out int c)) {
                    if (c == 1) contacts++;
                    seen[p] = c + 1;
                } else {
                    seen[p] = 1;
                }
            }
            return contacts;
        }

        static void append_triangle_preserve_all(DMesh3 dst, Vector3d[] verts, Index3i f)
        {
            if (dst.AppendTriangle(f) >= 0)
                return;
            int a = dst.AppendVertex(verts[f.a]);
            int b = dst.AppendVertex(verts[f.b]);
            int c = dst.AppendVertex(verts[f.c]);
            dst.AppendTriangle(a, b, c);
        }

        static int map_vert_pos(Vector3d pos, Dictionary<Vector3d, int> posToIdx, List<Vector3d> verts, ref AxisAlignedBox3d box)
        {
            Vector3d key = canon_pos(pos);
            if (posToIdx.TryGetValue(key, out int idx))
                return idx;
            idx = verts.Count;
            posToIdx[key] = idx;
            verts.Add(key);
            box.Contain(key);
            return idx;
        }

        static long edge_key(int u, int v)
        {
            return u < v ? ((long)u << 32) | (uint)v : ((long)v << 32) | (uint)u;
        }

        internal static void add_edge_inc(Dictionary<long, List<HalfEdgeInc>> edgeInc, int u, int v, int opp, int tri)
        {
            long key = edge_key(u, v);
            if (!edgeInc.TryGetValue(key, out var list)) {
                list = new List<HalfEdgeInc>(2);
                edgeInc[key] = list;
            }
            list.Add(new HalfEdgeInc { tri = tri, u = u, v = v, opp = opp });
        }

        static void add_boundary_edge(List<(int tri, int otherVert, int oppVert)>[] perVert, int v, int tri, int other, int opp)
        {
            if (perVert[v] == null) perVert[v] = new List<(int, int, int)>(2);
            perVert[v].Add((tri, other, opp));
        }

        static bool edges_are_winding_balanced(List<long> edgeKeys, Dictionary<long, List<HalfEdgeInc>> edgeInc)
        {
            for (int i = 0; i < edgeKeys.Count; ++i) {
                var inc = edgeInc[edgeKeys[i]];
                if (inc.Count == 0) continue;
                int u0 = inc[0].u < inc[0].v ? inc[0].u : inc[0].v;
                int v0 = inc[0].u < inc[0].v ? inc[0].v : inc[0].u;
                int balance = 0;
                for (int j = 0; j < inc.Count; ++j) {
                    if (inc[j].u == u0 && inc[j].v == v0) balance++;
                    else if (inc[j].u == v0 && inc[j].v == u0) balance--;
                }
                if (balance != 0)
                    return false;
            }
            return true;
        }

        static bool has_uncancelled_invalid_faces(List<Index3i> tris, bool[] faceValid)
        {
            // Check whether invalid triangles are purely exact opposite-winding canceling pairs on identical vertex triples;
            // any uncancelled invalid triangle in a winding-closed solid belongs to a broken crease or closed sliver shell
            // (even if sharing a bowtie vertex or non-manifold edge with a valid solid).
            var invalidTripleNet = new Dictionary<(int, int, int), int>();
            for (int t = 0; t < tris.Count; ++t) {
                if (faceValid[t]) continue;
                Index3i f = tris[t];
                int a = f.a, b = f.b, c = f.c;
                int sign = 1;
                if (a > b) { int tmp = a; a = b; b = tmp; sign = -sign; }
                if (b > c) { int tmp = b; b = c; c = tmp; sign = -sign; }
                if (a > b) { int tmp = a; a = b; b = tmp; sign = -sign; }
                var key = (a, b, c);
                invalidTripleNet.TryGetValue(key, out int cur);
                invalidTripleNet[key] = cur + sign;
            }
            foreach (var kv in invalidTripleNet) {
                if (kv.Value != 0)
                    return true;
            }
            return false;
        }

        static bool safe_normalize(Vector3d v, out Vector3d unit, out double len)
        {
            double maxC = max_abs(v);
            if (!(maxC > 0) || !MathUtil.IsFinite(maxC)) {
                unit = Vector3d.Zero;
                len = 0;
                return false;
            }
            int e = pow2_exp(maxC);
            Vector3d sv = scale_vec(v, -e);
            double slen = sv.Length;
            if (!(slen > 0) || !MathUtil.IsFinite(slen)) {
                unit = Vector3d.Zero;
                len = 0;
                return false;
            }
            unit = sv / slen;
            len = ExactPoint3.ScaleB(slen, e);
            return MathUtil.IsFinite(len) && len > 0;
        }

        /// <summary>
        /// Deterministically orients each manifold edge-connected component of valid triangles consistently so that
        /// DoubleSided thickening treats creases identically regardless of per-triangle winding flips or nearby slivers.
        /// </summary>
        static void orient_manifold_components_deterministically(List<Index3i> tris, bool[] faceValid, Vector3d[] faceNormal)
        {
            int nt = tris.Count;
            var edgeInc = new Dictionary<long, List<(int tri, int u, int v)>>(nt * 2, PairKeys.Comparer);
            for (int t = 0; t < nt; ++t) {
                if (!faceValid[t]) continue;
                Index3i f = tris[t];
                add_orient_edge(edgeInc, f.a, f.b, t);
                add_orient_edge(edgeInc, f.b, f.c, t);
                add_orient_edge(edgeInc, f.c, f.a, t);
            }

            var adj = new List<(int nb, bool sameDir)>[nt];
            for (int t = 0; t < nt; ++t) adj[t] = new List<(int, bool)>(3);
            var keys = new List<long>(edgeInc.Keys);
            keys.Sort();
            foreach (long key in keys) {
                var list = edgeInc[key];
                if (list.Count != 2) continue;
                var a = list[0];
                var b = list[1];
                bool sameDir = a.u == b.u && a.v == b.v;
                adj[a.tri].Add((b.tri, sameDir));
                adj[b.tri].Add((a.tri, sameDir));
            }

            var visited = new bool[nt];
            var flipped = new bool[nt];
            var queue = new Queue<int>();
            for (int seed = 0; seed < nt; ++seed) {
                if (!faceValid[seed] || visited[seed]) continue;
                visited[seed] = true;
                queue.Enqueue(seed);
                while (queue.Count > 0) {
                    int cur = queue.Dequeue();
                    bool curFlip = flipped[cur];
                    var nbrs = adj[cur];
                    for (int i = 0; i < nbrs.Count; ++i) {
                        int nb = nbrs[i].nb;
                        if (visited[nb]) continue;
                        visited[nb] = true;
                        flipped[nb] = nbrs[i].sameDir ? !curFlip : curFlip;
                        queue.Enqueue(nb);
                    }
                }
            }

            for (int t = 0; t < nt; ++t) {
                if (flipped[t]) {
                    Index3i f = tris[t];
                    tris[t] = new Index3i(f.a, f.c, f.b);
                    faceNormal[t] = -faceNormal[t];
                }
            }
        }

        static void add_orient_edge(Dictionary<long, List<(int tri, int u, int v)>> map, int u, int v, int tri)
        {
            long key = u < v ? ((long)u << 32) | (uint)v : ((long)v << 32) | (uint)u;
            if (!map.TryGetValue(key, out var list)) {
                list = new List<(int, int, int)>(2);
                map[key] = list;
            }
            list.Add((tri, u, v));
        }

        // renumbers vertices by coordinates (ties by the old id) and sorts the triangles, each rotated to its lowest vertex, by coordinates
        static void canonicalize_input_order(ref Vector3d[] verts, ref List<Index3i> tris)
        {
            int nv = verts.Length;
            var order = new int[nv];
            for (int i = 0; i < nv; ++i) order[i] = i;
            var v0 = verts;
            Array.Sort(order, (x, y) => { int c = compare_points(v0[x], v0[y]); return c != 0 ? c : x.CompareTo(y); });
            var newId = new int[nv];
            var nverts = new Vector3d[nv];
            for (int i = 0; i < nv; ++i) { newId[order[i]] = i; nverts[i] = verts[order[i]]; }
            var nt = new List<Index3i>(tris.Count);
            foreach (Index3i f in tris) nt.Add(rotate_to_lowest_vertex(nverts, new Index3i(newId[f.a], newId[f.b], newId[f.c])));
            nt.Sort((f, g) => { int c = f.a.CompareTo(g.a); if (c != 0) return c; c = f.b.CompareTo(g.b); return c != 0 ? c : f.c.CompareTo(g.c); });
            verts = nverts;
            tris = nt;
        }

        static int compare_points(Vector3d p, Vector3d q)
        {
            int c = p.x.CompareTo(q.x);
            if (c != 0) return c;
            c = p.y.CompareTo(q.y);
            return c != 0 ? c : p.z.CompareTo(q.z);
        }

        // the triangle with its vertices cyclically rotated (orientation kept) so that the lowest vertex, by coordinates, comes first
        static Index3i rotate_to_lowest_vertex(Vector3d[] verts, Index3i f)
        {
            if (compare_points(verts[f.b], verts[f.a]) < 0 && compare_points(verts[f.b], verts[f.c]) <= 0) return new Index3i(f.b, f.c, f.a);
            if (compare_points(verts[f.c], verts[f.a]) < 0 && compare_points(verts[f.c], verts[f.b]) < 0) return new Index3i(f.c, f.a, f.b);
            return f;
        }

        static int[] canonicalize_coplanar_normals(int nt, Vector3d[] verts, List<Index3i> tris,
            bool[] faceValid, Vector3d[] faceNormal,
            List<long> edgeKeys, Dictionary<long, List<HalfEdgeInc>> edgeInc)
        {
            var adj = new List<int>[nt];
            for (int t = 0; t < nt; ++t) adj[t] = new List<int>(3);

            foreach (long key in edgeKeys) {
                var inc = edgeInc[key];
                if (inc.Count != 2) continue;
                var e0 = inc[0];
                var e1 = inc[1];
                if (!(e0.u == e1.v && e0.v == e1.u)) continue;
                if (faceNormal[e0.tri].Dot(faceNormal[e1.tri]) > CoplanarDotThreshold) {
                    adj[e0.tri].Add(e1.tri);
                    adj[e1.tri].Add(e0.tri);
                }
            }

            var patchId = new int[nt];
            for (int t = 0; t < nt; ++t) patchId[t] = -1;
            int nextPatch = 0;
            var queue = new Queue<int>();
            var members = new List<int>();

            for (int seed = 0; seed < nt; ++seed) {
                if (!faceValid[seed] || patchId[seed] >= 0) continue;
                int pid = nextPatch++;
                Vector3d seedNormal = faceNormal[seed];
                patchId[seed] = pid;
                members.Clear();
                queue.Clear();
                queue.Enqueue(seed);
                while (queue.Count > 0) {
                    int cur = queue.Dequeue();
                    members.Add(cur);
                    var nbrs = adj[cur];
                    for (int i = 0; i < nbrs.Count; ++i) {
                        int nb = nbrs[i];
                        if (patchId[nb] >= 0) continue;
                        if (seedNormal.Dot(faceNormal[nb]) > CoplanarDotThreshold) {
                            patchId[nb] = pid;
                            queue.Enqueue(nb);
                        }
                    }
                }
                if (members.Count > 1) {
                    members.Sort();
                    double maxPatchComp = 0;
                    for (int i = 0; i < members.Count; ++i) {
                        Index3i f = tris[members[i]];
                        maxPatchComp = Math.Max(maxPatchComp, Math.Max(max_abs(verts[f.b] - verts[f.a]), max_abs(verts[f.c] - verts[f.a])));
                    }
                    if (maxPatchComp > 0 && MathUtil.IsFinite(maxPatchComp)) {
                        int pExp = pow2_exp(maxPatchComp);
                        Vector3d weighted = Vector3d.Zero;
                        for (int i = 0; i < members.Count; ++i) {
                            Index3i f = tris[members[i]];
                            Vector3d se1 = scale_vec(verts[f.b] - verts[f.a], -pExp);
                            Vector3d se2 = scale_vec(verts[f.c] - verts[f.a], -pExp);
                            weighted += se1.Cross(se2);
                        }
                        double len = weighted.Length;
                        if (len > 0 && MathUtil.IsFinite(len)) {
                            Vector3d canon = weighted / len;
                            for (int i = 0; i < members.Count; ++i)
                                faceNormal[members[i]] = canon;
                        }
                    }
                }
            }
            return patchId;
        }

        static void link_umbrella_tris(Dictionary<long, List<int>> vertTriAdj, int v, int t0, int t1)
        {
            add_vt_link(vertTriAdj, vt_key(v, t0), t1);
            add_vt_link(vertTriAdj, vt_key(v, t1), t0);
        }

        static void add_vt_link(Dictionary<long, List<int>> map, long key, int nbTri)
        {
            if (!map.TryGetValue(key, out var list)) {
                list = new List<int>(2);
                map[key] = list;
            }
            if (!list.Contains(nbTri))
                list.Add(nbTri);
        }

        static long vt_key(int v, int tri)
        {
            return ((long)v << 32) | (uint)tri;
        }

        static void record_vertex_convex_edge(List<ConvexEdgeInfo>[] perVert, int u, int v, int t0, int t1,
            (Vector3d n, double rhs)? bevelPlane, (Vector3d nA, Vector3d nB)? partnerNormal,
            Vector3d[] profileWorkOffsets = null, bool wasEndpointClipped = false, WedgeEnds ends = null)
        {
            var info = new ConvexEdgeInfo {
                triA = t0,
                triB = t1,
                endU = u,
                endV = v,
                bevel = bevelPlane,
                partnerNormals = partnerNormal,
                profileWorkOffsets = profileWorkOffsets,
                wasEndpointClipped = wasEndpointClipped,
                ends = ends != null && ends.AtA != null ? ends : null
            };
            if (perVert[u] == null) perVert[u] = new List<ConvexEdgeInfo>(4);
            if (perVert[v] == null) perVert[v] = new List<ConvexEdgeInfo>(4);
            perVert[u].Add(info);
            perVert[v].Add(info);
        }

        /// <summary> (#2062) |n1 + n2| up to which two face normals count as antiparallel (a blade tip): 2 / this exceeds every allowed MiterLimit (1e4 at most), so the wedge between them is a bevel </summary>
        const double NearRazorSumLength = 1e-4;

        /// <summary> (#2062) per face, the number of faces of its patch (the faces with the same patch id; -1, the patch id of an invalid face, counts its own group) </summary>
        internal static int[] patch_face_counts(int[] patchId)
        {
            var count = new Dictionary<int, int>();
            foreach (int pid in patchId) { count.TryGetValue(pid, out int c); count[pid] = c + 1; }
            var result = new int[patchId.Length];
            for (int t = 0; t < patchId.Length; ++t) result[t] = count[patchId[t]];
            return result;
        }

        /// <summary>
        /// (#2062) The joins at the blades of the mesh: edges whose miter is longer than MiterLimit, so that their wedge ends in a bevel. <see cref="Used"/> is set where such a join
        /// differs from the one without this object (null: none does). The derivation is in docs/design/MITERED_BLADE_JOINS.md
        /// </summary>
        internal sealed class BladeJoins
        {
            internal bool Used;
        }

        /// <summary> (#2062) two faces with these normals form a blade: they meet at less than about 29 degrees, and their miter (1 / cos of half the angle of the normals) is longer than the limit </summary>
        internal static bool is_blade(Vector3d n1, Vector3d n2, double miterLimit) => (n1 + n2).Length * Math.Max(miterLimit, BladeMiter) < 2.0;
        /// <summary> (#2062) the miter from which on an edge counts as a blade where MiterLimit is smaller, so that a low limit does not change the corners of a box </summary>
        const double BladeMiter = 4.0;

        /// <summary> (#2062) part of n1 + n2 along the edge, relative to its length, up to which the bevel direction of a blade is taken from n1 + n2 (rounding, not a patch normal) </summary>
        const double BladeTilt = 1e-6;

        /// <summary>
        /// (#2062) The bevel direction of a blade's wedge from the edge itself: perpendicular to it and to n1 - n2, away from the face. n1 + n2 gives that direction only while both normals
        /// are perpendicular to the edge; the mean normal of a patch is not, and for nearly opposite normals its tilt decides the direction of the sum. False where n1 + n2 is good
        /// (every crease of two faces with their own normals) or is no blade.
        /// </summary>
        internal static bool blade_rim_direction(Vector3d pa, Vector3d pb, Vector3d pc0, Vector3d n1, Vector3d n2, double miterLimit, out Vector3d rim)
        {
            rim = Vector3d.Zero;
            Vector3d sum = n1 + n2;
            double sumLen = sum.Length;
            if (!(sumLen > 1e-12) || !is_blade(n1, n2, miterLimit) || !safe_normalize(pb - pa, out Vector3d edge, out _))
                return false;
            if (Math.Abs(sum.Dot(edge)) <= BladeTilt * sumLen)
                return false;
            // (the same bits whichever of the two normals the caller lists first, #2051: the order changes the sign only, and the face decides it)
            if (!safe_normalize((n1 - n2).Cross(edge), out rim, out _))
                return false;
            if (rim.Dot(pc0 - pa) > 0)
                rim = -rim;
            return true;
        }

        /// <summary> (#2062) the point x of the plane through rim and n with n . x = 1 and rim . x = miterLimit: where the offset plane of a blade's face meets the bevel </summary>
        internal static Vector3d blade_bevel_point(Vector3d rim, Vector3d n, double miterLimit) => miterLimit * rim + (1.0 - miterLimit * rim.Dot(n)) * blade_bevel_slide(rim, n);

        /// <summary> (#2062) the vector w of the plane through rim and n with n . w = 1 and rim . w = 0: moves a point of the bevel plane onto a shifted plane of the face </summary>
        internal static Vector3d blade_bevel_slide(Vector3d rim, Vector3d n)
        {
            Vector3d w = n - rim.Dot(n) * rim;
            return w / w.LengthSquared;
        }

        /// <summary> how far behind its vertex a corner may reach (-axis . x), in units of d: 0.01, less at short edges </summary>
        internal static double back_stop_rhs(List<(Vector3d dir, double rhs, double maxLenNorm)> edges)
        {
            double rhs = 0.01;
            for (int i = 0; i < edges.Count; ++i)
                rhs = Math.Min(rhs, 0.25 * edges[i].maxLenNorm);
            return rhs;
        }

        /// <summary>
        /// (#2062) True where the back stop of a corner (-axis . x at most <paramref name="backStopRhs"/>) cuts into the cone of the vertex, the points with dir . x at most 0 for every edge:
        /// those within 1 are the points the corner has to cover. It never does where the axis is a combination of the reversed edge directions, as at an ordinary convex corner; the mean of a
        /// blade's normals can point anywhere.
        /// </summary>
        internal static bool back_stop_cuts_vertex_cone(List<(Vector3d dir, double rhs, double maxLenNorm)> edges, Vector3d axis, double backStopRhs)
        {
            // (the box holds the unit ball; -axis . x is largest at a vertex of the clipped box)
            var cone = ConvexPolyhedron.CreateBox(1.0);
            for (int i = 0; i < edges.Count; ++i)
                if (!cone.Clip(edges[i].dir, 0.0, 1e-12))
                    return false;
            var used = cone.CollectUsedVertexIndices();
            for (int i = 0; i < used.Count; ++i)
                if (-axis.Dot(cone.Verts[used[i]]) > 0.1 * backStopRhs)
                    return true;
            return false;
        }

        /// <summary>
        /// (#2062) Two of the bevels at a vertex differ, in any bit: a rim corner, or a tip that is only nearly straight, whose two wedges do not share their cap. A straight tip of two
        /// coplanar patches with a vertex in its middle has one bevel direction, its wedges share the cap (#2051), and it needs no corner
        /// </summary>
        internal static bool has_two_bevels(List<(Vector3d n, double rhs)> planes)
        {
            if (planes != null)
                for (int i = 1; i < planes.Count; ++i)
                    if (planes[i].n != planes[0].n)
                        return true;
            return false;
        }

        /// <summary>
        /// (#2062) True where the corner polyhedron of a vertex could not be built (emit_vertex_corner_clipped returned false) and the vertex is a rim vertex of a thin blade:
        /// among its convex edges at least two join faces whose normals are antiparallel within <see cref="NearRazorSumLength"/>, and one of the two faces belongs to a patch of
        /// several coplanar faces. Derivation: the normal of such a patch is the mean of its faces' normals, up to acos(CoplanarDotThreshold) = 1.4e-5 rad off the crease planes of the
        /// faces; for a pair of normals with |n1 + n2| of the same order, the bevel direction u = (n1 + n2) / |n1 + n2| of the wedge is set by that tilt, not by the rim, the corners of the
        /// rim vertices have fewer than three distinct normals (or no strict cone axis) and are dropped, and the offset has a notch at each of them, a result vertex on the input surface.
        /// A vertex in the middle of a straight tip (the two near-antiparallel edges are collinear, a subdivided knife edge) is not a rim vertex: its missing corner is correct, the two collinear wedges share their cap (#2051).
        /// </summary>
        internal static bool thin_rim_corner_lost(List<ConvexEdgeInfo> edgesAtV, int v, HashSet<int> umbSet, Vector3d[] workVerts, Vector3d[] faceNormal, int[] patchFaces)
        {
            if (edgesAtV == null)
                return false;
            var nearDirs = new List<Vector3d>(2);
            bool merged = false;
            for (int i = 0; i < edgesAtV.Count; ++i) {
                var e = edgesAtV[i];
                if (!umbSet.Contains(e.triA) && !umbSet.Contains(e.triB))
                    continue;
                if ((faceNormal[e.triA] + faceNormal[e.triB]).Length > NearRazorSumLength)
                    continue;
                // (the direction of the edge away from the vertex)
                Vector3d d = workVerts[e.endU == v ? e.endV : e.endU] - workVerts[v];
                double len = d.Length;
                if (!(len > 0))
                    continue;
                nearDirs.Add(d / len);
                // (a merged patch: the canonical normal was written over the normals of its faces, so it differs from the face's own normal by rounding or more)
                merged |= patchFaces[e.triA] > 1 || patchFaces[e.triB] > 1;
            }
            if (!merged)
                return false;
            // a rim vertex has two such edges that are not the two halves of one straight tip: their directions away from the vertex are not opposite (the vertex of a straight tip, a
            // subdivided knife edge, needs no corner: the two collinear wedges share their cap, #2051)
            for (int i = 0; i < nearDirs.Count; ++i)
                for (int j = i + 1; j < nearDirs.Count; ++j)
                    if (-nearDirs[i].Dot(nearDirs[j]) <= CoplanarDotThreshold)
                        return true;
            return false;
        }

        static int collect_umbrella_convex_edges(List<ConvexEdgeInfo> edgesAtV, HashSet<int> umbSet,
            out List<(Vector3d n, double rhs)> extraPlanes)
        {
            extraPlanes = null;
            if (edgesAtV == null || edgesAtV.Count == 0)
                return 0;
            int count = 0;
            for (int i = 0; i < edgesAtV.Count; ++i) {
                var e = edgesAtV[i];
                bool inA = umbSet.Contains(e.triA);
                bool inB = umbSet.Contains(e.triB);
                if (!inA && !inB)
                    continue;
                count++;
                if (e.bevel.HasValue) {
                    if (extraPlanes == null) extraPlanes = new List<(Vector3d, double)>(2);
                    extraPlanes.Add(e.bevel.Value);
                }
                if (!(inA && inB) && e.partnerNormals.HasValue) {
                    // Cross-shell non-manifold convex sector: include the partner face plane (rhs = 1.0 in d-normalized coords)
                    // so neither shell's single-umbrella corner overshoots the cross-shell wedge.
                    if (extraPlanes == null) extraPlanes = new List<(Vector3d, double)>(2);
                    Vector3d partnerN = inA ? e.partnerNormals.Value.nB : e.partnerNormals.Value.nA;
                    extraPlanes.Add((partnerN, double.NaN)); // NaN sentinel signals unit face plane (rhs = d)
                }
            }
            return count;
        }

        /// <summary>
        /// Sorts an even-valence non-manifold edge cyclically using exact Orient3d radial order, arranges same-ray
        /// coplanar opposite-winding ties to alternate cleanly with their cyclic neighbors (handling both touching
        /// exterior solids and cavity-touching-wall edges), links interior umbrella pairs, and collects the &gt; pi sectors and the material sectors &lt; pi (own convex edges, #1956).
        /// </summary>
        static void collect_nonmanifold_sectors(Vector3d[] workVerts, Vector3d[] faceNormals, int uRef, int vRef,
            List<HalfEdgeInc> inc, Dictionary<long, List<int>> vertTriAdj, List<NonManifoldSector> sectorsOut)
        {
            int fwd = 0, rev = 0;
            for (int i = 0; i < inc.Count; ++i) {
                if (inc[i].u == uRef && inc[i].v == vRef) fwd++;
                else if (inc[i].u == vRef && inc[i].v == uRef) rev++;
            }
            if (fwd != rev || fwd == 0)
                return;

            Vector3d pa = workVerts[uRef], pb = workVerts[vRef];
            Vector3d refOpp = workVerts[inc[0].opp];
            // Oriented unit half-plane normal of inc[0]: (pb - pa) x (opp - pa) normalized, immune to cancellation/underflow.
            Vector3d refNormal = (inc[0].u == uRef ? 1.0 : -1.0) * faceNormals[inc[0].tri];

            var sorted = new List<HalfEdgeInc>(inc);
            sorted.Sort((a, b) => compare_radial_exact(pa, pb, refOpp, refNormal, uRef, workVerts, faceNormals, a, b));

            // Adjust same-ray coplanar groups (where Orient3d == 0 and same half-plane) so their internal fwd/rev
            // order alternates cleanly with the preceding distinct-ray face (handles both exterior touch & cavity touch).
            // Start traversal from an unbalanced group (e.g. a singleton ray) when one exists so every balanced group
            // inspects an already-finalized predecessor regardless of which ray inc[0] landed on.
            int m = sorted.Count;
            var groupStart = new List<int>();
            for (int i = 0; i < m; ++i) {
                if (i == 0 || !same_radial_ray(pa, pb, refOpp, refNormal, uRef, workVerts, faceNormals, sorted[i - 1], sorted[i]))
                    groupStart.Add(i);
            }
            int ng = groupStart.Count;
            if (ng > 1) {
                int startG = 0;
                for (int g = 0; g < ng; ++g) {
                    int sIdx = groupStart[g];
                    int eIdx = g + 1 < ng ? groupStart[g + 1] : m;
                    int gf = 0, gr = 0;
                    for (int j = sIdx; j < eIdx; ++j) {
                        if (sorted[j].u == uRef) gf++;
                        else gr++;
                    }
                    if (gf != gr) {
                        startG = g;
                        break;
                    }
                }
                for (int step = 0; step < ng; ++step) {
                    int g = (startG + step) % ng;
                    int sIdx = groupStart[g];
                    int eIdx = g + 1 < ng ? groupStart[g + 1] : m;
                    if (eIdx - sIdx < 2) continue;
                    int prevIdx = (sIdx - 1 + m) % m;
                    bool prevIsFwd = sorted[prevIdx].u == uRef;
                    var fwdList = new List<HalfEdgeInc>();
                    var revList = new List<HalfEdgeInc>();
                    for (int j = sIdx; j < eIdx; ++j) {
                        if (sorted[j].u == uRef) fwdList.Add(sorted[j]);
                        else revList.Add(sorted[j]);
                    }
                    bool wantFwd = !prevIsFwd;
                    int fi = 0, ri = 0;
                    for (int j = sIdx; j < eIdx; ++j) {
                        if ((wantFwd && fi < fwdList.Count) || ri >= revList.Count)
                            sorted[j] = fwdList[fi++];
                        else
                            sorted[j] = revList[ri++];
                        wantFwd = !wantFwd;
                    }
                }
            }

            for (int i = 0; i < m; ++i) {
                var cur = sorted[i];
                var nxt = sorted[(i + 1) % m];
                bool curFwd = cur.u == uRef;
                bool nxtFwd = nxt.u == uRef;
                if (curFwd == nxtFwd)
                    continue;

                int sectorOrient = ExactPredicates.Orient3d(pa, pb, workVerts[cur.opp], workVerts[nxt.opp]);
                bool sectorOverPi = sectorOrient < 0;

                if (!curFwd && nxtFwd) {
                    link_umbrella_tris(vertTriAdj, uRef, cur.tri, nxt.tri);
                    link_umbrella_tris(vertTriAdj, vRef, cur.tri, nxt.tri);
                    if (sectorOverPi) {
                        sectorsOut.Add(new NonManifoldSector {
                            uRef = uRef, vRef = vRef, triA = nxt.tri, triB = cur.tri, oppA = nxt.opp, isExterior = false
                        });
                    } else if (sectorOrient > 0) {
                        // (#1956) a material sector of less than pi: a convex edge of its own solid, as a manifold edge of two faces
                        sectorsOut.Add(new NonManifoldSector {
                            uRef = uRef, vRef = vRef, triA = nxt.tri, triB = cur.tri, oppA = nxt.opp, isExterior = false, ownConvex = true
                        });
                    }
                } else if (curFwd && !nxtFwd) {
                    if (sectorOverPi) {
                        sectorsOut.Add(new NonManifoldSector {
                            uRef = uRef, vRef = vRef, triA = cur.tri, triB = nxt.tri, oppA = cur.opp, isExterior = true
                        });
                    }
                }
            }
        }

        static bool same_radial_ray(Vector3d pa, Vector3d pb, Vector3d refOpp, Vector3d refNormal, int uRef,
            Vector3d[] workVerts, Vector3d[] faceNormals, HalfEdgeInc a, HalfEdgeInc b)
        {
            Vector3d oa = workVerts[a.opp], ob = workVerts[b.opp];
            return radial_half(pa, pb, refOpp, refNormal, uRef, workVerts, faceNormals, a)
                == radial_half(pa, pb, refOpp, refNormal, uRef, workVerts, faceNormals, b)
                && ExactPredicates.Orient3d(pa, pb, oa, ob) == 0;
        }

        static int compare_radial_exact(Vector3d pa, Vector3d pb, Vector3d refOpp, Vector3d refNormal, int uRef,
            Vector3d[] workVerts, Vector3d[] faceNormals, HalfEdgeInc a, HalfEdgeInc b)
        {
            if (a.tri == b.tri) return 0;
            Vector3d oa = workVerts[a.opp], ob = workVerts[b.opp];
            int ha = radial_half(pa, pb, refOpp, refNormal, uRef, workVerts, faceNormals, a);
            int hb = radial_half(pa, pb, refOpp, refNormal, uRef, workVerts, faceNormals, b);
            if (ha != hb) return ha.CompareTo(hb);
            int o = ExactPredicates.Orient3d(pa, pb, oa, ob);
            if (o != 0) return o > 0 ? -1 : 1;
            bool aFwd = a.u == uRef;
            bool bFwd = b.u == uRef;
            if (aFwd != bFwd) return aFwd ? -1 : 1;
            return a.tri.CompareTo(b.tri);
        }

        static int radial_half(Vector3d pa, Vector3d pb, Vector3d refOpp, Vector3d refNormal, int uRef,
            Vector3d[] workVerts, Vector3d[] faceNormals, HalfEdgeInc e)
        {
            int o = ExactPredicates.Orient3d(pa, pb, refOpp, workVerts[e.opp]);
            if (o > 0) return 0;
            if (o < 0) return 1;
            Vector3d eNormal = (e.u == uRef ? 1.0 : -1.0) * faceNormals[e.tri];
            return eNormal.Dot(refNormal) >= 0 ? 0 : 1;
        }

        static List<List<int>> partition_vertex_umbrellas(int v, List<int> incTris, Dictionary<long, List<int>> vertTriAdj)
        {
            var result = new List<List<int>>(1);
            var visited = new HashSet<int>();
            var queue = new Queue<int>();
            for (int i = 0; i < incTris.Count; ++i) {
                int seed = incTris[i];
                if (!visited.Add(seed)) continue;
                var comp = new List<int>();
                queue.Enqueue(seed);
                while (queue.Count > 0) {
                    int cur = queue.Dequeue();
                    comp.Add(cur);
                    if (vertTriAdj.TryGetValue(vt_key(v, cur), out var nbrs)) {
                        for (int j = 0; j < nbrs.Count; ++j) {
                            int nb = nbrs[j];
                            if (visited.Add(nb))
                                queue.Enqueue(nb);
                        }
                    }
                }
                comp.Sort();
                result.Add(comp);
            }
            return result;
        }

        static double anchored_signed_volume(Vector3d[] verts, List<Index3i> tris)
        {
            int nv = verts.Length;
            var parent = new int[nv];
            for (int i = 0; i < nv; ++i) parent[i] = i;
            for (int i = 0; i < tris.Count; ++i) {
                Index3i f = tris[i];
                dsu_union(parent, f.a, f.b);
                dsu_union(parent, f.b, f.c);
            }
            var compAnchor = new int[nv];
            for (int i = 0; i < nv; ++i) compAnchor[i] = -1;
            double sum = 0;
            for (int i = 0; i < tris.Count; ++i) {
                Index3i f = tris[i];
                int root = dsu_find(parent, f.a);
                if (compAnchor[root] < 0) compAnchor[root] = f.a;
                Vector3d o = verts[compAnchor[root]];
                Vector3d a = verts[f.a] - o;
                Vector3d b = verts[f.b] - o;
                Vector3d c = verts[f.c] - o;
                sum += a.Cross(b).Dot(c);
            }
            return sum / 6.0;
        }

        static int dsu_find(int[] parent, int x)
        {
            while (parent[x] != x) {
                parent[x] = parent[parent[x]];
                x = parent[x];
            }
            return x;
        }

        static void dsu_union(int[] parent, int a, int b)
        {
            int ra = dsu_find(parent, a), rb = dsu_find(parent, b);
            if (ra != rb) parent[rb] = ra;
        }

        static void append_canonical_quad(DMesh3 dst, int a0, int b0, int b1, int a1, int aId, int bId)
        {
            if (aId < bId) {
                dst.AppendTriangle(a0, b0, b1);
                dst.AppendTriangle(a0, b1, a1);
            } else {
                dst.AppendTriangle(a0, b0, a1);
                dst.AppendTriangle(b0, b1, a1);
            }
        }

        static bool is_strictly_positive_polyhedron(DMesh3 dst, int firstTriId, Vector3d interiorPoint)
        {
            for (int tid = firstTriId; tid < dst.MaxTriangleID; ++tid) {
                if (!dst.IsTriangle(tid)) continue;
                Index3i t = dst.GetTriangle(tid);
                if (ExactPredicates.Orient3d(dst.GetVertex(t.a), dst.GetVertex(t.b), dst.GetVertex(t.c), interiorPoint) >= 0)
                    return false;
            }
            return true;
        }

        // the least |n . e| of a face normal n against a unit edge e of the face that counts as a face that does not lie in its offset plane (the rounding of a normal is about 1e-16)
        const double FlatVertexMismatch = 1e-12;
        // the points between the two corners of the convex edge are used up to this multiple of d from the vertex (two faces at 0.16 degrees; the hole needs nearly coplanar faces)
        const double FlatVertexReach = 1 + 1e-6;
        // no cells at a vertex of an open sheet with a rim nearer than this multiple of d (the largest distance of a corner: d and the shift of a plane, at most 1e-3 d)
        const double FlatVertexRimClearance = 1.002;

        /// <summary>
        /// (#2363) The cells that close the hole over a vertex with exactly one convex edge where nearly coplanar faces share one plane. The faces of a patch take its mean normal, so their
        /// edges are no longer perpendicular to it (by up to 1e-5 or so), and the two prisms at an edge are shifted along the edge against each other. The wedge of the convex edge ends at the
        /// vertex, and between its end and the prisms of the other faces a hole as deep as d and about 1e-5 d wide stays open. (With two convex edges or more the corner polyhedron fills it.)
        /// The hole lies in the cone from the vertex v over the polygon of the points v + d n of the faces around it (docs/design/MITERED_OFFSET_ALGORITHM.md, P2). The cells are the
        /// tetrahedra of v and a fan of that polygon. The corners are at d from v (a shifted plane, <see cref="PatchPlanes"/>, as far as its prisms) and the points of the wedge at most
        /// <see cref="FlatVertexReach"/> times d, so the cells stay inside the ball around v. The offset contains it, except near the rim of
        /// an open sheet, where the caller asks for no cells. Returns the number of cells
        /// </summary>
        static int append_flat_vertex_cells(DMesh3 dst, int v, List<int> umb, Vector3d[] verts, List<Index3i> tris, Vector3d[] normal, int[] patchId, double side, double d,
            PatchPlanes planes, List<ConvexEdgeInfo> convexEdges, List<int> triCounts, ref double reach)
        {
            // the faces in their order around v
            var byFirst = new Dictionary<int, int>(umb.Count);
            foreach (int t in umb) {
                int k = tris[t].a == v ? 0 : tris[t].b == v ? 1 : 2;
                byFirst[tris[t][(k + 1) % 3]] = t;
            }
            if (byFirst.Count != umb.Count)
                return 0;
            var around = new List<int>(umb.Count);
            bool mismatch = false;
            for (int t = umb[0]; around.Count < umb.Count;) {
                around.Add(t);
                int k = tris[t].a == v ? 0 : tris[t].b == v ? 1 : 2;
                int w = tris[t][(k + 2) % 3];
                if (byFirst.TryGetValue(w, out int next) == false)
                    return 0;       // (an open umbrella)
                Vector3d e = verts[w] - verts[v];
                double tol = FlatVertexMismatch * e.Length;
                if (is_same_offset_plane(patchId[t], normal[t], patchId[next], normal[next]) == false && (Math.Abs(normal[t].Dot(e)) > tol || Math.Abs(normal[next].Dot(e)) > tol))
                    mismatch = true;
                t = next;
                if (t == umb[0] && around.Count < umb.Count)
                    return 0;
            }
            if (mismatch == false)
                return 0;
            // the convex edge: the faces on its two sides follow each other around v
            int second = -1;
            ConvexEdgeInfo edge = default;
            foreach (ConvexEdgeInfo c in convexEdges)
                for (int i = 0; i < around.Count; ++i) {
                    int t = around[i], next = around[(i + 1) % around.Count];
                    if ((c.triA == t && c.triB == next) || (c.triA == next && c.triB == t)) { second = (i + 1) % around.Count; edge = c; }
                }
            if (second < 0)
                return 0;
            // the corner of each prism over v, bit for bit, one per plane; from the plane after the convex edge around to that edge, whose two corners come last
            Vector3d corner(int t)
            {
                if (planes != null && planes.Has(patchId[t])) return planes.Shift(verts[v], normal[t], patchId[t], side, d);
                Vector3d off = d * normal[t];
                return side > 0 ? verts[v] + off : verts[v] - off;
            }
            var top = new List<Vector3d>(around.Count + 2);
            for (int i = 1; i <= around.Count; ++i) {
                int t = around[(second + i) % around.Count], prev = around[(second + i - 1) % around.Count];
                if (is_same_offset_plane(patchId[t], normal[t], patchId[prev], normal[prev]))
                    continue;
                if (i == around.Count) {
                    // between them the other points of the wedge's end at v: the cells share that polygon with the wedge, else a gap of an ulp stays between the two
                    Vector3d p0 = corner(prev), p1 = corner(t);
                    var between = new List<Vector3d>(2);
                    // (a wedge that was clipped at its ends and has no shifted plane keeps no record of its points)
                    Vector3d[] end = edge.ends != null || edge.profileWorkOffsets != null ? edge.WorkPointsAt(v, verts[v]) : Array.Empty<Vector3d>();
                    foreach (Vector3d q in end)
                        if (q != verts[v] && q != p0 && q != p1 && (q - verts[v]).Length <= FlatVertexReach * d) between.Add(q);
                    between.Sort((x, y) => (x - p0).Dot(p1 - p0).CompareTo((y - p0).Dot(p1 - p0)));
                    top.AddRange(between);
                }
                top.Add(corner(t));
            }
            if (top.Count < 3)
                return 0;
            int cells = 0;
            for (int i = 1; i + 1 < top.Count; ++i) {
                Vector3d a = top[0], b = top[i], c = top[i + 1];
                int o = ExactPredicates.Orient3d(a, b, c, verts[v]);
                if (o == 0)
                    continue;
                if (o > 0) { Vector3d x = b; b = c; c = x; }
                int iv = dst.AppendVertex(verts[v]), ia = dst.AppendVertex(a), ib = dst.AppendVertex(b), ic = dst.AppendVertex(c);
                dst.AppendTriangle(ia, ib, ic);
                dst.AppendTriangle(ib, ia, iv);
                dst.AppendTriangle(ic, ib, iv);
                dst.AppendTriangle(ia, ic, iv);
                // (the exact test above proves the orientation; is_strictly_positive_polyhedron can fail for so thin a cell, because its rounded centroid can lie outside)
                if (triCounts != null) triCounts.Add(4);
                reach = Math.Max(reach, Math.Max((a - verts[v]).Length, Math.Max((b - verts[v]).Length, (c - verts[v]).Length)) / d);
                cells++;
            }
            return cells;
        }

        internal static bool append_prism(DMesh3 dst, Vector3d a0, Vector3d b0, Vector3d c0,
            Vector3d a1, Vector3d b1, Vector3d c1, int idA, int idB, int idC, ref bool nonPositivePolyhedron)
        {
            if (ExactPredicates.Orient3d(a0, b0, c0, a1) <= 0)
                return false;
            int firstTri = dst.MaxTriangleID;
            int ia0 = dst.AppendVertex(a0), ib0 = dst.AppendVertex(b0), ic0 = dst.AppendVertex(c0);
            int ia1 = dst.AppendVertex(a1), ib1 = dst.AppendVertex(b1), ic1 = dst.AppendVertex(c1);
            dst.AppendTriangle(ia0, ic0, ib0);
            dst.AppendTriangle(ia1, ib1, ic1);
            append_canonical_quad(dst, ia0, ib0, ib1, ia1, idA, idB);
            append_canonical_quad(dst, ib0, ic0, ic1, ib1, idB, idC);
            append_canonical_quad(dst, ic0, ia0, ia1, ic1, idC, idA);
            Vector3d mid = (a0 + b0 + c0 + a1 + b1 + c1) * (1.0 / 6.0);
            if (!is_strictly_positive_polyhedron(dst, firstTri, mid))
                nonPositivePolyhedron = true;
            return true;
        }

        /// <summary>
        /// Emits the closed convex mitered (or bevel-clamped) wedge along a convex dihedral edge (pa -> pb).
        /// Fast path emits an explicit extruded convex prism matching the adjacent face prisms bit-for-bit on their
        /// canonical diagonals; when an asymmetric endpoint face plane would be protruded by the miter (e.g. a hip
        /// roof ridge meeting a shallower hip face), the wedge is clipped cleanly against the violating endpoint plane(s).
        /// </summary>
        internal static bool emit_edge_wedge(DMesh3 dst, Vector3d pa, Vector3d pb, int idA, int idB, Vector3d pc0,
            Vector3d n1, Vector3d n2, double d, double miterLimit, bool isNegSide, int refTriA, int refTriB,
            List<List<int>>[] vertUmbrellas, Dictionary<long, int> vertTriToUmb, Vector3d[] faceNormals,
            out (Vector3d n, double rhs)? bevelPlane, ref bool nonPositivePolyhedron, int[] patchId = null, PatchPlanes planes = null, WedgeClipBook book = null)
        {
            return emit_edge_wedge(dst, pa, pb, idA, idB, pc0, n1, n2, d, miterLimit, isNegSide,
                refTriA, refTriB, vertUmbrellas, vertTriToUmb, faceNormals,
                out bevelPlane, out _, out _, ref nonPositivePolyhedron, patchId, planes, null, book);
        }

        internal static bool emit_edge_wedge(DMesh3 dst, Vector3d pa, Vector3d pb, int idA, int idB, Vector3d pc0,
            Vector3d n1, Vector3d n2, double d, double miterLimit, bool isNegSide, int refTriA, int refTriB,
            List<List<int>>[] vertUmbrellas, Dictionary<long, int> vertTriToUmb, Vector3d[] faceNormals,
            out (Vector3d n, double rhs)? bevelPlane, out Vector3d[] wedgeProfile, out bool wasEndpointClipped,
            ref bool nonPositivePolyhedron, int[] patchId = null, PatchPlanes planes = null, WedgeEnds ends = null, WedgeClipBook book = null)
        {
            return emit_edge_wedge(dst, pa, pb, idA, idB, pc0, n1, n2, d, miterLimit, isNegSide,
                refTriA, refTriB, vertUmbrellas, vertTriToUmb, faceNormals,
                out bevelPlane, out wedgeProfile, out wasEndpointClipped,
                ref nonPositivePolyhedron, patchId, planes, ends, book, null, out _);
        }

        internal static bool emit_edge_wedge(DMesh3 dst, Vector3d pa, Vector3d pb, int idA, int idB, Vector3d pc0,
            Vector3d n1, Vector3d n2, double d, double miterLimit, bool isNegSide, int refTriA, int refTriB,
            List<List<int>>[] vertUmbrellas, Dictionary<long, int> vertTriToUmb, Vector3d[] faceNormals,
            out (Vector3d n, double rhs)? bevelPlane, out Vector3d[] wedgeProfile, out bool wasEndpointClipped,
            ref bool nonPositivePolyhedron, int[] patchId, PatchPlanes planes, WedgeEnds ends, WedgeClipBook book,
            CertifiedOctree dropOctree, out bool droppedByOctree)
        {
            bevelPlane = null;
            wedgeProfile = null;
            wasEndpointClipped = false;
            droppedByOctree = false;

            // Cross-section polygon in cyclic order around (pb - pa): [0, d*n1, miter/bevel..., d*n2].
            var profile = new List<Vector3d>(5) { Vector3d.Zero, d * n1 };

            Vector3d sum = n1 + n2;
            double sumLen = sum.Length;
            Vector3d rim = Vector3d.Zero;
            bool bladeRim = book?.Blades != null && blade_rim_direction(pa, pb, pc0, n1, n2, miterLimit, out rim);
            if (bladeRim) {
                book.Blades.Used = true;
                bevelPlane = (rim, miterLimit * d);
                profile.Add(d * blade_bevel_point(rim, n1, miterLimit));
                profile.Add(d * blade_bevel_point(rim, n2, miterLimit));
            } else if (sumLen > 1e-12) {
                Vector3d u = sum / sumLen;
                // (#2051) the miter and bevel points are computed from the two normals in a fixed order (the lexicographically smaller one first), whichever of them the caller
                // lists first: the wedges of two collinear edges that meet at a vertex (a straight crease of two coplanar patches with a vertex in its middle) list the faces in
                // either order, and u . n1 and u . n2 differ in the last bit; the cap they share at that vertex then differed by an ulp, and the exact union kept the
                // hair-thin membrane between the two caps, a result vertex on the input surface
                bool swapped = n2.x < n1.x || (n2.x == n1.x && (n2.y < n1.y || (n2.y == n1.y && n2.z < n1.z)));
                Vector3d m1 = swapped ? n2 : n1;
                double cosAlpha = MathUtil.Clamp(u.Dot(m1), 1e-15, 1.0);
                double miterRatio = 1.0 / cosAlpha;
                if (miterRatio <= miterLimit) {
                    profile.Add((d * miterRatio) * u);
                } else {
                    double sinAlpha = Math.Sqrt(Math.Max(0.0, 1.0 - cosAlpha * cosAlpha));
                    Vector3d w = m1 - cosAlpha * u;
                    double wLen = w.Length;
                    double s = sinAlpha > 1e-12 ? (1.0 - miterLimit * cosAlpha) / sinAlpha : 0.0;
                    if (sinAlpha > 1e-12 && wLen > 1e-12 && s > Math.Min(1e-7 * miterLimit, 1e-6)) {
                        w /= wLen;
                        // (b1 is near the smaller normal, b2 near the other: the profile lists the one near n1 first)
                        Vector3d bSmall = d * (miterLimit * u + s * w);
                        Vector3d bLarge = d * (miterLimit * u - s * w);
                        Vector3d b1 = swapped ? bLarge : bSmall;
                        Vector3d b2 = swapped ? bSmall : bLarge;
                        // Guard against double-precision rounding collapse at either endpoint (pa or pb) when d is near
                        // MinRelativeDistance: check all three fan triangles at both pa and pb symmetrically, falling back
                        // to the single-vertex bevel apex (d * miterLimit) * u instead of dropping the edge wedge.
                        Vector3d a0Chk = pa + profile[0], b0Chk = pb + profile[0];
                        int s0 = ExactPredicates.Orient3d(a0Chk, pa + profile[1], pa + b1, b0Chk);
                        int s1 = ExactPredicates.Orient3d(a0Chk, pa + b1, pa + b2, b0Chk);
                        int s2 = ExactPredicates.Orient3d(a0Chk, pa + b2, pa + d * n2, b0Chk);
                        int s0b = ExactPredicates.Orient3d(b0Chk, pb + b1, pb + profile[1], a0Chk);
                        int s1b = ExactPredicates.Orient3d(b0Chk, pb + b2, pb + b1, a0Chk);
                        int s2b = ExactPredicates.Orient3d(b0Chk, pb + d * n2, pb + b2, a0Chk);
                        bevelPlane = (u, miterLimit * d);
                        if (s0 != 0 && s1 == s0 && s2 == s0 && s0b == s0 && s1b == s0 && s2b == s0) {
                            profile.Add(b1);
                            profile.Add(b2);
                        } else {
                            profile.Add((d * miterLimit) * u);
                        }
                    } else {
                        bevelPlane = (u, miterLimit * d);
                        profile.Add((d * miterLimit) * u);
                    }
                }
            } else {
                // Exact or near-180-degree razor fold (n1 ~ -n2): emit orthogonal bevel cap at MiterLimit * d.
                if (!safe_normalize(pb - pa, out Vector3d edgeUnit, out _))
                    return false;
                // (the same normal whichever of the two the caller lists first, #2051: two collinear wedges share their cap at the vertex between them)
                Vector3d outDir = (n2.x < n1.x || (n2.x == n1.x && (n2.y < n1.y || (n2.y == n1.y && n2.z < n1.z))) ? n2 : n1).Cross(edgeUnit);
                double oLen = outDir.Length;
                if (!(oLen > 1e-12))
                    return false;
                Vector3d u = outDir / oLen;
                if (u.Dot(pc0 - pa) > 0)
                    u = -u;
                Vector3d b1 = d * (n1 + miterLimit * u);
                Vector3d b2 = d * (n2 + miterLimit * u);
                bevelPlane = (u, miterLimit * d);
                profile.Add(b1);
                profile.Add(b2);
            }

            profile.Add(d * n2);

            // Verify consistent strictly non-zero orientation across every fan triangle of the cross-section at both pa and pb.
            int k = profile.Count;
            Vector3d a0 = pa + profile[0], b0 = pb + profile[0];
            int firstSign = ExactPredicates.Orient3d(a0, pa + profile[1], pa + profile[2], b0);
            if (firstSign == 0 || ExactPredicates.Orient3d(b0, pb + profile[2], pb + profile[1], a0) != firstSign)
                return false;
            for (int i = 2; i < k - 1; ++i) {
                if (ExactPredicates.Orient3d(a0, pa + profile[i], pa + profile[i + 1], b0) != firstSign
                    || ExactPredicates.Orient3d(b0, pb + profile[i + 1], pb + profile[i], a0) != firstSign)
                    return false;
            }
            if (firstSign < 0) {
                Vector3d tmpP = pa; pa = pb; pb = tmpP;
                int tmpId = idA; idA = idB; idB = tmpId;
            }

            // The end-cap points at pa and pb. With the per-plane rule (planes != null) the two face points of the cross-section lie on the shifted planes of the two patches
            // (the same function the prism caps use, so the wedge face and the prism cap share their points bit for bit) and a miter apex is moved onto both.
            double sideSign = isNegSide ? -1.0 : +1.0;
            var ptsA = new Vector3d[k];
            var ptsB = new Vector3d[k];
            for (int i = 0; i < k; ++i) { ptsA[i] = pa + profile[i]; ptsB[i] = pb + profile[i]; }
            bool shiftedA = planes != null && patchId != null && refTriA >= 0 && planes.Has(patchId[refTriA]);
            bool shiftedB = planes != null && patchId != null && refTriB >= 0 && planes.Has(patchId[refTriB]);
            if (shiftedA || shiftedB) {
                int pidA = shiftedA ? patchId[refTriA] : -1, pidB = shiftedB ? patchId[refTriB] : -1;
                Vector3d fA = shiftedA ? faceNormals[refTriA] : n1, fB = shiftedB ? faceNormals[refTriB] : n2;
                if (shiftedA) { ptsA[1] = planes.Shift(pa, fA, pidA, sideSign, d); ptsB[1] = planes.Shift(pb, fA, pidA, sideSign, d); }
                if (shiftedB) { ptsA[k - 1] = planes.Shift(pa, fB, pidB, sideSign, d); ptsB[k - 1] = planes.Shift(pb, fB, pidB, sideSign, d); }
                if (bladeRim) {
                    // (#2062) the bevel points of a blade move with their face points onto the shifted planes, along the bevel plane: else the wedge's face is off the prism cap next to it by
                    // the spread of the patch, and the slivers between the two do not survive the rounding
                    for (int e = 0; e < 2; ++e) {
                        Vector3d q = e == 0 ? pa : pb;
                        Vector3d[] pts = e == 0 ? ptsA : ptsB;
                        if (shiftedA) pts[2] = q + (profile[2] + ((planes.Shift(q, fA, pidA, sideSign, d) - q).Dot(n1) - d) * blade_bevel_slide(rim, n1));
                        if (shiftedB) pts[3] = q + (profile[3] + ((planes.Shift(q, fB, pidB, sideSign, d) - q).Dot(n2) - d) * blade_bevel_slide(rim, n2));
                    }
                }
                if (k == 4 && ((shiftedA && shiftedB) || WedgeApexShiftConsistentEnabled)) {
                    double g = n1.Dot(n2), det = 1.0 - g * g;
                    if (det > 1e-6) {
                        for (int e = 0; e < 2; ++e) {
                            Vector3d q = e == 0 ? pa : pb;
                            double d1 = shiftedA ? (planes.Shift(q, fA, pidA, sideSign, d) - q).Dot(n1) - d : 0.0, d2 = shiftedB ? (planes.Shift(q, fB, pidB, sideSign, d) - q).Dot(n2) - d : 0.0;
                            Vector3d corr = ((d1 - g * d2) / det) * n1 + ((d2 - g * d1) / det) * n2;
                            if (e == 0) ptsA[2] = pa + profile[2] + corr; else ptsB[2] = pb + profile[2] + corr;
                        }
                        // (#2607) the cross-section with the moved apex must keep the orientation of the unshifted one at both ends. Where the two patches meet at a shallow angle
                        // and their shifts differ by more than d (1 - cos angle), the apex that is moved onto both shifted planes lies far beyond the two face points and the section is
                        // a bowtie: its inverted triangles stay in the union as a sheet pinched against the offset surface (Success with self-intersections). Then the apex keeps its
                        // miter position (it is off the shifted planes by at most the shift; the face points stay on them, shared with the prism caps)
                        if (!wedge_section_not_inverted(ptsA, ptsB, pa, pb, profile)) {
                            ptsA[2] = pa + profile[2];
                            ptsB[2] = pb + profile[2];
                        }
                    }
                }
                if (ends != null && (book == null || !book.Collecting)) { ends.IdA = idA; ends.IdB = idB; ends.AtA = ptsA; ends.AtB = ptsB; }
            }

            // Check whether any convex capping face plane (distinct from n1, n2, with n . (other - vPos) < 0)
            // in idA's or idB's umbrella(s) is violated by the unclipped wedge miter.
            List<(Vector3d n, Vector3d origin, double offset, int patch)> clipPlanes = null;
            collect_violated_endpoint_planes(idA, refTriA, refTriB, pa, pb, profile, n1, n2, d, sideSign, vertUmbrellas, vertTriToUmb, faceNormals, patchId, ref clipPlanes);
            collect_violated_endpoint_planes(idB, refTriA, refTriB, pb, pa, profile, n1, n2, d, sideSign, vertUmbrellas, vertTriToUmb, faceNormals, patchId, ref clipPlanes);

            double clipEps = Math.Max(1e-11 * d, 1e-15 * Math.Max(max_abs(pa), max_abs(pb)));
            List<(Vector3d n, Vector3d origin, double offset, int patch)> ownPlanes = clipPlanes;
            List<((Vector3d n, Vector3d origin, double offset, int patch) plane, bool nearA, double farLift)> clipTapers = null;
            if (book != null) {
                var bookKey = (isNegSide, refTriA, refTriB);
                if (book.Collecting) {
                    // (first pass: the wedge is only planned, its cap polygons and clip planes are booked and it counts as not emitted)
                    book.Add(bookKey, new WedgeClipPlan { IdA = idA, IdB = idB, PtsA = ptsA, PtsB = ptsB, Eps = clipEps, Own = clipPlanes });
                    return false;
                }
                clipPlanes = book.Merge(bookKey, clipPlanes);
                clipTapers = book.TapersOf(bookKey);
            }

            for (int attempt = 0; attempt < 2 && clipPlanes != null; ++attempt) {
                // Asymmetric convex corner (e.g. hip roof ridge): clip wedge polyhedron directly in work coordinates
                // using origin-shifted plane evaluations so unclipped vertices stay bit-identical to adjacent face prisms
                // while clipEps remains tiny relative to d even at MinRelativeDistance (1e-12).
                var poly = ConvexPolyhedron.CreateExtrudedPrism(ptsA, ptsB, idA, idB, isNegSide);
                bool clippedAll = true;
                for (int i = 0; i < clipPlanes.Count && clippedAll; ++i) {
                    double clipOffset = clipPlanes[i].offset;
                    // (the clip plane of a face is its shifted plane: n . x <= sideSign * c)
                    if (planes != null && planes.Has(clipPlanes[i].patch))
                        clipOffset = sideSign * planes.C(clipPlanes[i].patch, sideSign, d) - clipPlanes[i].n.Dot(clipPlanes[i].origin);
                    double[] lift = clipTapers != null && WedgeClipPlan.TryGetTaper(clipTapers, clipPlanes[i], out var taper) ? taper_lifts(poly, taper, pa, pb, d) : null;
                    clippedAll = poly.Clip(clipPlanes[i].n, clipPlanes[i].origin, clipOffset, clipEps, capKind: 0, lift: lift);
                }
                if (clippedAll && WedgeWallBehindPrismEnabled)
                    put_clipped_wall_points_behind_prism_walls(poly, ptsA, ptsB, k, book);
                if (clippedAll) {
                    wasEndpointClipped = true;
                    return poly.EmitScaled(dst, Vector3d.Zero, 1.0, ref nonPositivePolyhedron, minVol6: 1e-12 * d * d * d,
                        outTriKinds: null, dropOctree: dropOctree, droppedByOctree: out droppedByOctree);
                }
                if (ReferenceEquals(clipPlanes, ownPlanes))
                    return false;
                // (planes inherited from a wedge that shares a cap must not remove this wedge: it goes on with its own planes, or none, as before #2579)
                clipPlanes = ownPlanes;
            }

            wedgeProfile = profile.ToArray();

            if (dropOctree != null && try_drop_wedge_prism_by_octree(dropOctree, ptsA, ptsB)) {
                droppedByOctree = true;
                return true;
            }

            int firstTri = dst.MaxTriangleID;
            var va = new int[k];
            var vb = new int[k];
            Vector3d vSum = Vector3d.Zero;
            for (int i = 0; i < k; ++i) {
                Vector3d pA = ptsA[i];
                Vector3d pB = ptsB[i];
                va[i] = dst.AppendVertex(pA);
                vb[i] = dst.AppendVertex(pB);
                vSum += pA + pB;
            }

            // End caps at pa (outward -edgeDir) and pb (outward +edgeDir)
            for (int i = 1; i < k - 1; ++i) {
                dst.AppendTriangle(va[0], va[i + 1], va[i]);
                dst.AppendTriangle(vb[0], vb[i], vb[i + 1]);
            }

            // Side quads with exact canonical diagonals matching both +n and -n face prisms
            for (int i = 0; i < k; ++i) {
                int j = (i + 1) % k;
                if (i == 0 && isNegSide) {
                    append_canonical_quad(dst, va[1], vb[1], vb[0], va[0], idA, idB);
                } else if (i == k - 1) {
                    if (isNegSide)
                        append_canonical_quad(dst, vb[k - 1], va[k - 1], va[0], vb[0], idB, idA);
                    else
                        append_canonical_quad(dst, va[0], vb[0], vb[k - 1], va[k - 1], idA, idB);
                } else {
                    append_canonical_quad(dst, vb[i], va[i], va[j], vb[j], idB, idA);
                }
            }
            Vector3d mid = vSum / (2.0 * k);
            if (!is_strictly_positive_polyhedron(dst, firstTri, mid))
                nonPositivePolyhedron = true;
            return true;
        }

        /// <summary>
        /// (#2607) false when a fan triangle of the wedge cross-section [apex, face 1, ..., face 2] at either end has the opposite orientation of the unshifted section
        /// (pa/pb + profile; the exact orientation test, a zero is not an inversion). The unshifted section is strictly oriented: emit_edge_wedge checked that before.
        /// A zero cannot matter: it means the moved apex lies on the ray of a face point and on that point's shifted plane, so it is the face point itself, and the degenerate section is not inverted.
        /// </summary>
        static bool wedge_section_not_inverted(Vector3d[] ptsA, Vector3d[] ptsB, Vector3d pa, Vector3d pb, List<Vector3d> profile)
        {
            int k = profile.Count;
            int firstSign = ExactPredicates.Orient3d(pa + profile[0], pa + profile[1], pa + profile[2], pb + profile[0]);
            for (int i = 1; i < k - 1; ++i) {
                if (ExactPredicates.Orient3d(ptsA[0], ptsA[i], ptsA[i + 1], ptsB[0]) == -firstSign
                    || ExactPredicates.Orient3d(ptsB[0], ptsB[i + 1], ptsB[i], ptsA[0]) == -firstSign)
                    return false;
            }
            return true;
        }

        /// <summary>
        /// (#2363) the lift of a tapered clip plane at every vertex of a wedge: zero on the shared cap, <c>farLift</c> on the other, linear between. The points of a cap get its value exactly
        /// (they lie in the cap plane only up to rounding), so the cut of the shared cap has the bits of the unlifted plane.
        /// </summary>
        internal static double[] taper_lifts(ConvexPolyhedron poly, (bool nearA, double farLift) taper, Vector3d pa, Vector3d pb, double d)
        {
            Vector3d near = taper.nearA ? pa : pb, edge = (taper.nearA ? pb : pa) - near;
            double len = edge.Length, tol = Math.Min(1e-3 * d, 0.25 * len);
            var lift = new double[poly.Verts.Count];
            for (int i = 0; i < lift.Length; ++i) {
                double along = edge.Dot(poly.Verts[i] - near) / len;
                lift[i] = Math.Abs(along) <= tol ? 0.0 : Math.Abs(along - len) <= tol ? taper.farLift : taper.farLift * (along / len);
            }
            return lift;
        }

        /// <summary> one planned wedge: its two end cap polygons (the points that are emitted, [apex, face 1, ..., face 2]) and its clip planes </summary>
        internal sealed class WedgeClipPlan
        {
            public int IdA, IdB;
            public Vector3d[] PtsA, PtsB;
            public double Eps;
            public List<(Vector3d n, Vector3d origin, double offset, int patch)> Own;
            public List<(Vector3d n, Vector3d origin, double offset, int patch)> Extra;
            public bool Shared;
            /// <summary> (#2363) the planes of <see cref="Extra"/> that rise along this wedge, with the end of the shared cap and the lift of the plane at the other end </summary>
            public List<((Vector3d n, Vector3d origin, double offset, int patch) plane, bool nearA, double farLift)> Tapers;

            internal static bool TryGetTaper(List<((Vector3d n, Vector3d origin, double offset, int patch) plane, bool nearA, double farLift)> tapers,
                (Vector3d n, Vector3d origin, double offset, int patch) q, out (bool nearA, double farLift) taper)
            {
                if (tapers != null)
                    for (int i = 0; i < tapers.Count; ++i)
                        if (WedgeClipBook.same_plane(tapers[i].plane, q)) { taper = (tapers[i].nearA, tapers[i].farLift); return true; }
                taper = default;
                return false;
            }
        }

        /// <summary>
        /// (#2579) Two wedges of the same two offset planes that meet at a vertex (the two halves of a straight crease with a vertex in its middle) have the same end cap there: the
        /// same points, opposite in orientation, listed in either order (the face order of the two halves decides), fanned from the apex, so the exact union cancels them. The points
        /// of a cap are only coplanar up to the rounding of the input, so the cancellation needs the two caps to be the same polygon. A wedge that a clip plane (a face next to
        /// its other end that the miter would protrude past) also cuts at this cap has a clipped polygon there, the other wedge the whole one: the two triangulations of the nearly
        /// coplanar points enclose a sliver the union keeps, a hair-thin membrane with its apex at the vertex, a result vertex on the input surface. The book plans every wedge
        /// first, then lets each clip plane that splits a cap (points strictly on both sides) clip all wedges that share that cap, until no wedge gets a plane it has not; a wedge
        /// that exchanges planes clips them in one canonical order.
        /// (#2363) A wedge collects a plane only if the plane falls away along its edge, so that every point it removes is more than d from the edge. Along the wedge on the other side
        /// of the shared cap the same plane may rise (a boss whose corner touches the edge of a box: each half of the edge has a face of the boss as clip plane): there it would cut the
        /// miter lower and lower and then the edge itself, down to the input. Such a plane is tapered: at the shared cap it is the same plane, bit for bit, so the caps still cancel, and
        /// toward the other end it is lifted linearly until it is clear of the cap there. The points it removes lie above the cut of the shared cap, so more than d from the edge, and the
        /// other end stays whole, so the plane is not passed on from there.
        /// </summary>
        internal sealed class WedgeClipBook
        {
            public bool Collecting;
            /// <summary> (#2062) the joins at the blades of the mesh, or null: the wedges have the bevel direction of n1 + n2 </summary>
            public BladeJoins Blades;
            /// <summary> (#2979) the result of the wall nudge by the bits of the clipped point, so that wedges that share an end cap move a shared split point alike. </summary>
            public readonly Dictionary<(long, long, long), Vector3d> NudgeMap = new Dictionary<(long, long, long), Vector3d>();
            /// <summary> (#2363) after Propagate: some wedge took over a clip plane that rises along it </summary>
            public bool HasTapers { get { for (int i = 0; i < plans.Count; ++i) if (plans[i].Tapers != null) return true; return false; } }
            public int Count => plans.Count;
            readonly Dictionary<(bool, int, int), WedgeClipPlan> byKey = new Dictionary<(bool, int, int), WedgeClipPlan>();
            readonly List<WedgeClipPlan> plans = new List<WedgeClipPlan>();

            public void Add((bool, int, int) key, WedgeClipPlan plan)
            {
                if (byKey.ContainsKey(key))
                    return;
                byKey[key] = plan;
                plans.Add(plan);
            }

            internal static bool same_plane((Vector3d n, Vector3d origin, double offset, int patch) a, (Vector3d n, Vector3d origin, double offset, int patch) b)
            {
                return a.n == b.n && a.origin == b.origin && a.offset == b.offset && a.patch == b.patch;
            }

            static bool has_plane(WedgeClipPlan p, (Vector3d n, Vector3d origin, double offset, int patch) q)
            {
                if (p.Own != null)
                    for (int i = 0; i < p.Own.Count; ++i) if (same_plane(p.Own[i], q)) return true;
                if (p.Extra != null)
                    for (int i = 0; i < p.Extra.Count; ++i) if (same_plane(p.Extra[i], q)) return true;
                return false;
            }

            // the same polygon: the same points in the same order, or in the reverse order after the apex (the two halves of a crease list their faces in either order)
            internal static bool same_cap(Vector3d[] a, Vector3d[] b)
            {
                if (a.Length != b.Length || a[0] != b[0]) return false;
                bool same = true, reversed = true;
                for (int i = 1; i < a.Length && (same || reversed); ++i) {
                    if (a[i] != b[i]) same = false;
                    if (a[i] != b[a.Length - i]) reversed = false;
                }
                return same || reversed;
            }

            // (the plane has cap points strictly on both sides: the same signed distance as ConvexPolyhedron.Clip)
            static bool splits_cap((Vector3d n, Vector3d origin, double offset, int patch) q, Vector3d[] cap, double eps)
            {
                bool hasOrigin = q.origin != Vector3d.Zero;
                bool outside = false, inside = false;
                for (int i = 0; i < cap.Length; ++i) {
                    double dist = hasOrigin ? q.n.Dot(cap[i] - q.origin) - q.offset : q.n.Dot(cap[i]) - q.offset;
                    if (dist > eps) outside = true;
                    else if (dist < -eps) inside = true;
                }
                return outside && inside;
            }

            public void Propagate()
            {
                // the wedge ends at each vertex, in the order the wedges were planned
                var atVertex = new Dictionary<int, List<(WedgeClipPlan p, bool atA)>>();
                for (int i = 0; i < plans.Count; ++i) {
                    var p = plans[i];
                    if (!atVertex.TryGetValue(p.IdA, out var la)) atVertex[p.IdA] = la = new List<(WedgeClipPlan p, bool atA)>(2);
                    la.Add((p, true));
                    if (!atVertex.TryGetValue(p.IdB, out var lb)) atVertex[p.IdB] = lb = new List<(WedgeClipPlan p, bool atA)>(2);
                    lb.Add((p, false));
                }
                // the groups of wedge ends with the same cap polygon at a vertex, each group listed from its first member
                var groups = new List<List<(WedgeClipPlan p, bool atA)>>();
                for (int i = 0; i < plans.Count; ++i) {
                    for (int side = 0; side < 2; ++side) {
                        var p = plans[i];
                        bool atA = side == 0;
                        var members = atVertex[atA ? p.IdA : p.IdB];
                        if (members.Count < 2)
                            continue;
                        Vector3d[] cap = atA ? p.PtsA : p.PtsB;
                        var g = new List<(WedgeClipPlan p, bool atA)>(members.Count);
                        bool first = true;
                        for (int j = 0; j < members.Count; ++j) {
                            if (!same_cap(members[j].atA ? members[j].p.PtsA : members[j].p.PtsB, cap))
                                continue;
                            if (ReferenceEquals(members[j].p, p) && members[j].atA == atA)
                                first = g.Count == 0;
                            g.Add(members[j]);
                        }
                        if (first && g.Count >= 2)
                            groups.Add(g);
                    }
                }
                bool changed = true;
                while (changed) {
                    changed = false;
                    for (int gi = 0; gi < groups.Count; ++gi) {
                        var g = groups[gi];
                        for (int ai = 0; ai < g.Count; ++ai) {
                            var a = g[ai];
                            int nOwn = a.p.Own != null ? a.p.Own.Count : 0;
                            int count = nOwn + (a.p.Extra != null ? a.p.Extra.Count : 0);
                            for (int qi = 0; qi < count; ++qi) {
                                var q = qi < nOwn ? a.p.Own[qi] : a.p.Extra[qi - nOwn];
                                if (!splits_cap(q, a.atA ? a.p.PtsA : a.p.PtsB, a.p.Eps))
                                    continue;
                                if (WedgeClipPlan.TryGetTaper(a.p.Tapers, q, out var t) && t.nearA != a.atA)
                                    continue;   // (lifted clear of this cap)
                                for (int bi = 0; bi < g.Count; ++bi) {
                                    var b = g[bi].p;
                                    if (bi == ai || ReferenceEquals(b, a.p) || has_plane(b, q))
                                        continue;
                                    if (b.Extra == null) b.Extra = new List<(Vector3d n, Vector3d origin, double offset, int patch)>(2);
                                    b.Extra.Add(q);
                                    Vector3d[] nearCap = g[bi].atA ? b.PtsA : b.PtsB, farCap = g[bi].atA ? b.PtsB : b.PtsA;
                                    if (q.n.Dot(farCap[0] - nearCap[0]) > 0.0) {
                                        if (b.Tapers == null) b.Tapers = new List<((Vector3d n, Vector3d origin, double offset, int patch) plane, bool nearA, double farLift)>(2);
                                        b.Tapers.Add((q, g[bi].atA, taper_far_lift(q, farCap)));
                                    }
                                    b.Shared = a.p.Shared = true;
                                    changed = true;
                                }
                            }
                        }
                    }
                }
            }

            // (the highest point of the far cap over the plane, and 1 % of d more: the plane that clips is the shifted one of the patch, up to 0.1 % of d off)
            static double taper_far_lift((Vector3d n, Vector3d origin, double offset, int patch) q, Vector3d[] farCap)
            {
                double max = double.NegativeInfinity;
                for (int i = 0; i < farCap.Length; ++i) max = Math.Max(max, q.n.Dot(farCap[i] - q.origin) - q.offset);
                return max + 0.01 * Math.Abs(q.offset);
            }

            /// <summary> the tapered planes of a wedge (null: none) </summary>
            public List<((Vector3d n, Vector3d origin, double offset, int patch) plane, bool nearA, double farLift)> TapersOf((bool, int, int) key)
            {
                return byKey.TryGetValue(key, out var p) ? p.Tapers : null;
            }

            /// <summary> the clip planes of a wedge in the second pass: its own, with those of the wedges it shares caps with, in one canonical order where planes are exchanged </summary>
            public List<(Vector3d n, Vector3d origin, double offset, int patch)> Merge((bool, int, int) key,
                List<(Vector3d n, Vector3d origin, double offset, int patch)> own)
            {
                if (!byKey.TryGetValue(key, out var p) || !p.Shared)
                    return own;
                var all = new List<(Vector3d n, Vector3d origin, double offset, int patch)>();
                if (own != null) all.AddRange(own);
                if (p.Extra != null)
                    for (int i = 0; i < p.Extra.Count; ++i) {
                        bool dup = false;
                        for (int j = 0; j < all.Count && !dup; ++j) dup = same_plane(all[j], p.Extra[i]);
                        if (!dup) all.Add(p.Extra[i]);
                    }
                all.Sort(compare_planes);
                return all;
            }

            static int compare_planes((Vector3d n, Vector3d origin, double offset, int patch) a, (Vector3d n, Vector3d origin, double offset, int patch) b)
            {
                int c = lex_compare_vec(a.n, b.n);
                if (c != 0) return c;
                c = lex_compare_vec(a.origin, b.origin);
                if (c != 0) return c;
                c = a.offset.CompareTo(b.offset);
                return c != 0 ? c : a.patch.CompareTo(b.patch);
            }
        }

        static void collect_violated_endpoint_planes(int vId, int refTriA, int refTriB, Vector3d vPos, Vector3d otherPos,
            List<Vector3d> profile, Vector3d n1, Vector3d n2, double d, double sideSign, List<List<int>>[] vertUmbrellas,
            Dictionary<long, int> vertTriToUmb, Vector3d[] faceNormals, int[] patchId,
            ref List<(Vector3d n, Vector3d origin, double offset, int patch)> clipPlanes)
        {
            if (vertUmbrellas[vId] == null)
                return;
            if (!safe_normalize(otherPos - vPos, out Vector3d edgeUnit, out _))
                return;

            int patchA = (patchId != null && refTriA >= 0 && refTriA < patchId.Length) ? patchId[refTriA] : -1;
            int patchB = (patchId != null && refTriB >= 0 && refTriB < patchId.Length) ? patchId[refTriB] : -1;
            int uiA = vertTriToUmb.TryGetValue(vt_key(vId, refTriA), out int aIdx) ? aIdx : -1;
            int uiB = (refTriB != refTriA && vertTriToUmb.TryGetValue(vt_key(vId, refTriB), out int bIdx)) ? bIdx : -1;
            if (uiA >= 0)
                collect_violated_umbrella_planes(vertUmbrellas[vId][uiA], vPos, edgeUnit, profile, n1, n2, patchA, patchB, d, sideSign, faceNormals, patchId, ref clipPlanes);
            if (uiB >= 0 && uiB != uiA)
                collect_violated_umbrella_planes(vertUmbrellas[vId][uiB], vPos, edgeUnit, profile, n1, n2, patchA, patchB, d, sideSign, faceNormals, patchId, ref clipPlanes);
        }

        static void collect_violated_umbrella_planes(List<int> umb, Vector3d vPos, Vector3d edgeUnit,
            List<Vector3d> profile, Vector3d n1, Vector3d n2, int patchA, int patchB, double d, double sideSign,
            Vector3d[] faceNormals, int[] patchId, ref List<(Vector3d n, Vector3d origin, double offset, int patch)> clipPlanes)
        {
            // Trigger clipping only for convex endpoint capping planes (n . edgeUnit < 0) that the unclipped
            // miter genuinely protrudes past (> 0.1% of d). Never clip against concave walls rising along the edge.
            double tol = d * (1.0 + 1e-3);
            for (int i = 0; i < umb.Count; ++i) {
                int tid = umb[i];
                int pid = (patchId != null && tid >= 0 && tid < patchId.Length) ? patchId[tid] : -1;
                Vector3d n = sideSign * faceNormals[tid];
                if (is_same_offset_plane(pid, n, patchA, n1) || is_same_offset_plane(pid, n, patchB, n2))
                    continue;
                if (n.Dot(edgeUnit) >= -1e-6)
                    continue;
                bool violated = false;
                for (int p = 1; p < profile.Count; ++p) {
                    if (n.Dot(profile[p]) > tol) {
                        violated = true;
                        // Stryker disable once Statement: violated is already true, so the remaining profile points cannot change it
                        break;
                    }
                }
                if (violated) {
                    if (clipPlanes == null) clipPlanes = new List<(Vector3d, Vector3d, double, int)>(2);
                    bool dup = false;
                    for (int c = 0; c < clipPlanes.Count; ++c) {
                        if (is_same_offset_plane(clipPlanes[c].patch, clipPlanes[c].n, pid, n)
                            && Math.Abs(n.Dot(vPos - clipPlanes[c].origin) + (d - clipPlanes[c].offset)) <= 1e-9 * d) {
                            dup = true;
                            // Stryker disable once Statement: dup is already true; the remaining planes cannot unset it
                            break;
                        }
                    }
                    if (!dup) clipPlanes.Add((n, vPos, d, pid));
                }
            }
        }

        /// <summary>
        /// Emits the closed convex mitered corner polyhedron for a vertex umbrella via exact indexed half-space
        /// clipping in normalized local offset coordinates (delta / d). Handles arbitrary vertex valences, sharp
        /// bevel-clamped acute apices, asymmetric convex corners (hip roofs), gently curved surfaces, and open rims.
        /// </summary>
        static bool emit_vertex_corner_clipped(DMesh3 dst, int v, List<int> umbrella, HashSet<int> umbSet,
            Vector3d[] workVerts, List<Index3i> tris, Vector3d[] faceNormals, int[] patchId, double side,
            List<(Vector3d n, double rhs)> extraPlanes, List<(int tri, int otherVert, int oppVert)> bndAtV,
            double d, double miterLimit, ref bool nonPositivePolyhedron, List<byte> outTriKinds, PatchPlanes pp,
            CertifiedOctree dropOctree, out bool droppedByOctree, Dictionary<long, List<HalfEdgeInc>> edgeInc, ref int cutBackCorners, ref int tipCuts, double tipFactor, bool shell = false, bool openSheet = false, BladeJoins blades = null, List<ConvexEdgeInfo> bladeEdges = null, OpenRims rims = null)
        {
            droppedByOctree = false;
            // 1. Collect deduplicated face normals and extra bevel/partner planes for this umbrella.
            var normals = new List<Vector3d>(umbrella.Count);
            var normalPatches = new List<int>(umbrella.Count);
            // Stryker disable once Arithmetic: initial capacity only
            var planes = new List<(Vector3d n, double rhs)>(umbrella.Count * 2 + 4);
            var absRhs = new List<double>();   // per face plane: the shifted rhs in the work frame (NaN: unshifted)
            Vector3d vPos = workVerts[v];
            Vector3d normalSum = Vector3d.Zero;

            for (int i = 0; i < umbrella.Count; ++i) {
                int tid = umbrella[i];
                Vector3d n = side * faceNormals[tid];
                int pid = (patchId != null && tid >= 0 && tid < patchId.Length) ? patchId[tid] : -1;
                bool dup = false;
                for (int j = 0; j < normals.Count; ++j) {
                    if (is_same_offset_plane(normalPatches[j], normals[j], pid, n)) { dup = true; break; }
                }
                if (!dup) {
                    normals.Add(n);
                    normalPatches.Add(pid);
                    planes.Add((n, pp != null && pp.Has(pid) ? pp.CornerRhs(vPos, faceNormals[tid], pid, side, d) : 1.0));
                    absRhs.Add(pp != null && pp.Has(pid) ? side * pp.C(pid, side, d) - n.Dot(vPos) : double.NaN);
                    normalSum += n;
                }
            }
            // (#2062) a corner of a blade may be cut wherever the cut is at least d from the vertex, so it is never dropped (the rim of an open sheet ends flush, it has no such corner)
            bool blade = false;
            if (blades != null && bladeEdges != null && !(shell && bndAtV != null && bndAtV.Count > 0))
                foreach (var e in bladeEdges)
                    blade |= is_blade(faceNormals[e.triA], faceNormals[e.triB], miterLimit);
            if (normals.Count < 3) {
                if (!blade || !has_two_bevels(extraPlanes))
                    return false;
                blades.Used = true;
            }

            // Collect incident edge directions first so they can also supply a strict supporting axis for acute corners.
            // Stryker disable once Arithmetic: initial capacity only
            var rawEdgePlanes = new List<(Vector3d dir, double rhs, double maxLenNorm)>(umbrella.Count + 2);
            for (int i = 0; i < umbrella.Count; ++i) {
                Index3i f = tris[umbrella[i]];
                add_unique_edge_plane(rawEdgePlanes, vPos, f.a == v ? workVerts[f.b] : workVerts[f.a], d, 0.02);
                add_unique_edge_plane(rawEdgePlanes, vPos, f.c == v ? workVerts[f.b] : workVerts[f.c], d, 0.02);
            }

            // Find a strict supporting axis nAvg of the normal cone (nAvg . n_i > 1e-9 for all i):
            //   1) Try normalized sum of face normals (balanced/curved corners).
            //   2) Fallback to normalized negative sum of incident edge directions (acute asymmetric base corners).
            //   3) Fallback to dual-cone half-space intersection of [-1,1]^3 clipped by (-n_i . x <= 0) and its centroid
            //      (avoids O(k^4) combinatorial search on high-valence non-convex/saddle stars).
            bool hasBackStop = try_strict_cone_axis(normals, normalSum, out Vector3d nAvg);
            if (!hasBackStop) {
                Vector3d negEdgeSum = Vector3d.Zero;
                for (int i = 0; i < rawEdgePlanes.Count; ++i) negEdgeSum -= rawEdgePlanes[i].dir;
                hasBackStop = try_strict_cone_axis(normals, negEdgeSum, out nAvg);
            }
            if (!hasBackStop) {
                var dualCone = ConvexPolyhedron.CreateBox(1.0);
                bool feasible = true;
                for (int i = 0; i < normals.Count; ++i) {
                    if (!dualCone.Clip(-normals[i], 0.0, 1e-12)) {
                        feasible = false;
                        break;
                    }
                }
                if (feasible) {
                    var coneUsed = dualCone.CollectUsedVertexIndices();
                    Vector3d centroid = Vector3d.Zero;
                    for (int i = 0; i < coneUsed.Count; ++i)
                        centroid += dualCone.Verts[coneUsed[i]];
                    hasBackStop = try_strict_cone_axis(normals, centroid, out nAvg);
                }
            }

            if (blade && hasBackStop && back_stop_cuts_vertex_cone(rawEdgePlanes, nAvg, back_stop_rhs(rawEdgePlanes))) {
                hasBackStop = false;
                blades.Used = true;
            }

            // (#2213) Keep rawEdgePlanes' overlap margin min(0.02, 0.25 * lenNorm) on !hasBackStop corners as well.
            // History: 0be3b183 (PR #1763, Round 2) added the -nAvg back-stop for shallow-dome backward spikes
            // (ShallowOpenDome, where hasBackStop is true) and defensively zeroed overlap when !hasBackStop (later
            // refactored in cd9087df, constant tightened 0.05 -> 0.02 in 2e0b3e2e).
            // Bound & safety:
            //   1. Voronoi cone: any x = v + d*p with dir_e . p > 0 along incident edge e = (v, w) is strictly closer
            //      to an interior point of e than to v, so v's Voronoi cone lies in cap_e {dir_e . p <= 0}.
            //   2. Adjacent coverage in the overlap slab 0 <= dir_e . (x - v) <= min(0.02*d, 0.25*|e|): every point
            //      of C(v) satisfies n_a.(x - v) <= d and n_b.(x - v) <= d (plus e's bevel plane when convex).
            //      - Side-convex e: the edge wedge W(e) covers the outward sector {n_a.(x-v) >= 0 or n_b.(x-v) >= 0};
            //        the complement lies on the non-offset side of M (absorbed by M union combined in Outward,
            //        discarded by M \ combined in Inward).
            //      - Side-reflex e (no wedge): in the plane perpendicular to e, the reflex valley {n_a.r >= 0, n_b.r >= 0}
            //        is Cone(u_a, u_b); any nonzero r = alpha*u_a + beta*u_b (alpha, beta >= 0) has r.u_a > 0 or r.u_b > 0,
            //        so with 0 <= n_k.r <= d it projects into face prism Q(f_a) or Q(f_b). Outside the valley lies on the
            //        non-offset side of M.
            //   3. Why positive overlap seals instead of moving the seam: at rhs = 0, C(v)'s side face and W(e)'s end-cap
            //      (or Q(f)'s wall) are nominally coplanar in different frames, opening a ~1-ulp winding-0 air crack;
            //      with rhs > max(clipEps, c * ulp(|vPos|) / dWork) (0.02 clears the ~4.4e-4 floor at d = 1e-12*extent
            //      while capping reach at 0.25*|e|), C(v)'s shifted boundary lies strictly inside W(e) union Q(f)
            //      (winding >= 1) and is discarded as internal by the union.
            //   4. Protrusion reach when !hasBackStop: along each incident edge direction dir_e, reach is at most
            //      min(0.02*d, 0.25*|e|). Along an oblique direction w nearly perpendicular to all incident edges
            //      (max_e(dir_e . w) << 1), the edge-plane slab alone reaches up to m / max_e(dir_e . w) and is
            //      bounded by the incident face planes n_i . p <= 1, Step 5 (boundLimit), and Step 6 (MiterLimit),
            //      with post-boolean distance verification failing closed rather than returning a wrong Success
            //      (tested on thin-walled !hasBackStop saddles next to a neighboring wall in SaddleCorner tests).
            var edgePlanes = rawEdgePlanes;

            if (extraPlanes != null) {
                for (int i = 0; i < extraPlanes.Count; ++i) {
                    double normRhs = double.IsNaN(extraPlanes[i].rhs) ? 1.0 : extraPlanes[i].rhs / d;
                    add_unique_plane_norm(planes, extraPlanes[i].n, normRhs);
                }
            }

            // Collect outward boundary-rim clipping planes for open-sheet umbrellas so convex/curved rims stay flush.
            // Skip any rim plane that cuts into another vertex of the same umbrella (reflex boundary corner).
            List<Vector3d> rimPlanes = null;
            if (bndAtV != null) {
                for (int i = 0; i < bndAtV.Count; ++i) {
                    var be = bndAtV[i];
                    if (!umbSet.Contains(be.tri)) continue;
                    if (!safe_normalize(workVerts[be.otherVert] - vPos, out Vector3d edgeUnit, out _)) continue;
                    Vector3d nFace = side * faceNormals[be.tri];
                    if (!safe_normalize(nFace.Cross(edgeUnit), out Vector3d rimOut, out _)) continue;
                    if (rimOut.Dot(workVerts[be.oppVert] - vPos) > 0)
                        rimOut = -rimOut;
                    if (rim_cuts_umbrella(rimOut, v, vPos, umbrella, workVerts, tris))
                        continue;
                    if (rimPlanes == null) rimPlanes = new List<Vector3d>(2);
                    bool dup = false;
                    for (int j = 0; j < rimPlanes.Count; ++j) {
                        if (rimPlanes[j].Dot(rimOut) > CoplanarDotThreshold) { dup = true; break; }
                    }
                    if (!dup) rimPlanes.Add(rimOut);
                }
            }

            // 2. Build initial box [-B, +B]^3 and clip by face planes, bevel/partner planes, back-stop, and rim planes.
            double B = 16.0;
            while (B < 4.0 * miterLimit) B *= 2.0;
            double clipEps = Math.Max(1e-11, 1e-13 * B);
            double boundLimit = 0.5 * B;

            const byte outerKind = (byte)OffsetPrimitiveKind.CornerOuter;
            const byte slabKind = (byte)OffsetPrimitiveKind.CornerOverlapSlab;
            var poly = ConvexPolyhedron.CreateBox(B, trackKinds: outTriKinds != null, initialKind: outerKind);
            // the clips are recorded to replay them in the absolute frame (CornerAbsoluteFrameEnabled)
            var absOps = CornerAbsoluteFrameEnabled ? new List<(Vector3d n, double rhs, double eps, byte kind, double abs)>() : null;
            int absFace = -1;
            bool clip_corner(Vector3d pn, double prhs, double peps, byte pkind)
            {
                if (absOps != null) absOps.Add((pn, prhs, peps, pkind, absFace >= 0 && absFace < absRhs.Count ? absRhs[absFace] : double.NaN));
                return poly.Clip(pn, prhs, peps, pkind);
            }
            // (#2062) what still reaches the box at a blade is cut at the miter limit, not dropped: every such plane is at least d from the vertex, so the ball the corner has to cover is kept
            bool cut_blade_tips()
            {
                if (!blade || !reaches_box(poly, poly.CollectUsedVertexIndices(), boundLimit))
                    return true;
                blades.Used = true;
                return cut_tips(poly, miterLimit, clip_corner, clipEps, outerKind);
            }
            for (int i = 0; i < planes.Count; ++i) {
                absFace = i;
                if (!clip_corner(planes[i].n, planes[i].rhs, clipEps, outerKind))
                    return false;
            }
            absFace = -1;
            if (hasBackStop) {
                if (!clip_corner(-nAvg, back_stop_rhs(edgePlanes), clipEps, slabKind))
                    return false;
            }
            if (rimPlanes != null) {
                for (int i = 0; i < rimPlanes.Count; ++i) {
                    if (!clip_corner(rimPlanes[i], 0.0, clipEps, outerKind))
                        return false;
                }
            }

            // 3. On strictly pointed cones (hasBackStop):
            //    (a) Pre-clamp symmetrically along +nAvg at MiterLimit BEFORE edgePlanes/boundLimit rejection.
            //        When the symmetric nAvg bevel cap is applied, do NOT apply an asymmetric single-vertex oblique cut
            //        to its tied rim corners (preserving exact symmetry and permutation/rotation invariance).
            //    (b) Otherwise, if oblique true outer apices exceed MiterLimit (e.g. asymmetric hip roof with
            //        nAvg . p <= MiterLimit < |p|), clip ALL oblique true outer apices exceeding MiterLimit simultaneously.
            //    (c) Relax edgePlanes ONLY for true outer shifted-face / bevel-cap apices (strictly in the positive
            //        dual cone n_i . p > 0 for all face normals, with >= 3 active planes), never for sideways pancakes.
            bool appliedBevelCap = false;
            if (hasBackStop) {
                var preUsed = poly.CollectUsedVertexIndices();
                bool exceedsAlongAxis = false;
                for (int i = 0; i < preUsed.Count; ++i) {
                    Vector3d p = poly.Verts[preUsed[i]];
                    if (nAvg.Dot(p) > miterLimit * (1.0 + 1e-5)) {
                        exceedsAlongAxis = true;
                        // Stryker disable once Statement: exceedsAlongAxis is already true; the remaining vertices cannot unset it
                        break;
                    }
                }
                if (exceedsAlongAxis) {
                    if (!clip_corner(nAvg, miterLimit, clipEps, outerKind))
                        return false;
                    add_unique_plane_norm(planes, nAvg, miterLimit);
                    appliedBevelCap = true;
                    preUsed = poly.CollectUsedVertexIndices();
                } else {
                    // Clip all oblique true outer apices exceeding MiterLimit simultaneously (symmetric, no secondary spike).
                    double clampThresh = miterLimit * (1.0 + 1e-5);
                    var clipDirs = new List<Vector3d>(4);
                    for (int i = 0; i < preUsed.Count; ++i) {
                        Vector3d p = poly.Verts[preUsed[i]];
                        if (Math.Abs(p.x) >= boundLimit || Math.Abs(p.y) >= boundLimit || Math.Abs(p.z) >= boundLimit)
                            continue;
                        if (!is_true_outer_apex(normals, planes, p))
                            continue;
                        double plen = p.Length;
                        if (plen > clampThresh)
                            add_unique_dir(clipDirs, p / plen);
                    }
                    if (clipDirs.Count > 0) {
                        for (int i = 0; i < clipDirs.Count; ++i) {
                            if (!clip_corner(clipDirs[i], miterLimit, clipEps, outerKind))
                                return false;
                            add_unique_plane_norm(planes, clipDirs[i], miterLimit);
                        }
                        appliedBevelCap = true;
                        preUsed = poly.CollectUsedVertexIndices();
                    }
                }

                for (int i = 0; i < preUsed.Count; ++i) {
                    Vector3d p = poly.Verts[preUsed[i]];
                    if (Math.Abs(p.x) >= boundLimit || Math.Abs(p.y) >= boundLimit || Math.Abs(p.z) >= boundLimit)
                        continue;
                    if (!is_true_outer_apex(normals, planes, p))
                        continue;
                    for (int e = 0; e < edgePlanes.Count; ++e) {
                        double proj = edgePlanes[e].dir.Dot(p);
                        if (proj > edgePlanes[e].rhs) {
                            double relaxed = Math.Min(edgePlanes[e].maxLenNorm, proj + 0.02);
                            if (relaxed > edgePlanes[e].rhs) {
                                if (ReferenceEquals(edgePlanes, rawEdgePlanes))
                                    edgePlanes = new List<(Vector3d dir, double rhs, double maxLenNorm)>(rawEdgePlanes);
                                edgePlanes[e] = (edgePlanes[e].dir, relaxed, edgePlanes[e].maxLenNorm);
                            }
                        }
                    }
                }
            }

            // 4. Clip by incident edge half-spaces.
            for (int i = 0; i < edgePlanes.Count; ++i) {
                if (!clip_corner(edgePlanes[i].dir, edgePlanes[i].rhs, clipEps, slabKind))
                    return false;
            }

            // 5. Reject unbounded saddle corners (any surviving vertex reaching the artificial box boundary).
            var used = poly.CollectUsedVertexIndices();
            if (used.Count < 4)
                return false;
            if (reaches_box(poly, used, boundLimit)) {
                // (DoubleSided: a vertex on the rim of an open sheet needs no corner, the sheet ends flush there. It gets here where no rim plane holds the corner, eg at a rim that is reflex by
                // noise, and would stand out past the sheet. Outward and Inward take closed solids only)
                if (shell && bndAtV != null && bndAtV.Exists(be => umbSet.Contains(be.tri)))
                    return false;
                // (#2363) Two kinds of vertex let the polyhedron grow to the box:
                //   - the face normals of the umbrella lie nearly on one great circle (a vertex of a finely faceted cylinder, or of a crease that bends slightly), or a shifted
                //     patch plane meets a nearly parallel one: the common point of three planes lies far out along an edge, and the edge planes were relaxed to reach it;
                //   - two edges of the vertex are nearly opposite (a vertex a little off a straight ridge): the overlap margin of their edge planes opens a long flat tip between them.
                // Without a corner the vertex stays exposed: a gap down to the input surface. Coverage does not need the relaxation (part 2 of the argument above holds at the unrelaxed
                // rhs), so the corner is cut back with the unrelaxed edge planes. A tip that is still longer than the miter limit is cut by the offset plane of the face across the ridge,
                // where the offset ends. Smaller overlap margins also shorten the tip, but a margin below the rounding noise of the patch planes leaves gaps (0.6 to 0.98 d in a sweep).
                for (int i = 0; i < rawEdgePlanes.Count; ++i) {
                    if (!clip_corner(rawEdgePlanes[i].dir, rawEdgePlanes[i].rhs, clipEps, slabKind))
                        return false;
                }
                used = poly.CollectUsedVertexIndices();
                if (max_reach(poly, used) > miterLimit * (1.0 + 1e-5)) {
                    for (int i = 0; i < umbrella.Count; ++i) {
                        if (ridge_plane_across(v, tris[umbrella[i]], umbrella[i], edgeInc, workVerts, faceNormals, side, d, out Vector3d n, out double rhs)
                            && !clip_corner(n, rhs, clipEps, outerKind))
                            return false;
                    }
                    used = poly.CollectUsedVertexIndices();
                }
                if (shell) {
                    // (DoubleSided: the corner ends flush with the rim across, a tip would stand out past the edge of an open sheet. The planes see only the faces next to the umbrella: a tip along
                    // a nearly flat strip runs on past them. What is longer than the natural miter of the corner is such a tip and is cut there. A corner that is
                    // unbounded without that cut stays rejected, except at a reflex rim, where no plane holds it, and where the face normals have a strict cone: a ridge that splits into a
                    // narrow fan, whose tip runs along the ridge up to the box. It ends flush at the rims of its sheet within its reach and at the natural miter, as in the other two modes below. A corner
                    // at a blade is already cut above)
                    bool atReflexRim = false;
                    for (int i = 0; i < umbrella.Count; ++i) {
                        // (#2062: at a blade no plane may be nearer than d to the vertex. The rim plane is that of the whole line of the rim edge, and beside the edge nothing else covers what it cuts)
                        if (rim_plane_across(v, tris[umbrella[i]], umbrella, tris, edgeInc, workVerts, faceNormals[umbrella[i]], d, out Vector3d n, out double rhs, out bool reflex)) {
                            if (blade && rhs < 1.0) {
                                rhs = 1.0;
                                blades.Used = true;
                            }
                            if (!clip_corner(n, rhs, clipEps, outerKind))
                                return false;
                        }
                        atReflexRim |= reflex;
                    }
                    if (!cut_blade_tips())
                        return false;
                    double shellReach = Math.Min(natural_miter(normals), miterLimit);
                    if (!atReflexRim && reaches_box(poly, poly.CollectUsedVertexIndices(), boundLimit)
                        && !(hasBackStop && clip_at_near_rims(v, rims, workVerts, faceNormals, d, shellReach, clip_corner, clipEps, outerKind)))
                        return false;
                    if (!cut_tips(poly, shellReach, clip_corner, clipEps, outerKind))
                        return false;
                    used = poly.CollectUsedVertexIndices();
                }
                else if (!blade && hasBackStop && used.Count >= 4 && reaches_box(poly, used, boundLimit)) {
                    // (Outward, Inward: a convex vertex a little off a straight ridge between faces that belong to larger patches. The planes across the ridge meet the patch planes at a flat
                    // angle, so the tip still reaches the box. It ends at the natural miter as above. Only where the face
                    // normals have a strict cone: at a saddle the corner stays rejected, and at a blade (#2062) the
                    // cut would leave a gap: the one at the miter limit below is for it)
                    if (!cut_tips(poly, Math.Min(natural_miter(normals), miterLimit), clip_corner, clipEps, outerKind))
                        return false;
                    used = poly.CollectUsedVertexIndices();
                }
                if (!cut_blade_tips())
                    return false;
                used = poly.CollectUsedVertexIndices();
                if (used.Count < 4 || reaches_box(poly, used, boundLimit))
                    return false;
                if (shell) {
                    // (DoubleSided: a tip that runs through the wall of a face across (a valley from this side) would come out on its other side; it ends at the offset plane there. After the
                    // box check: these planes must not bound a corner that is unbounded without them)
                    for (int i = 0; i < umbrella.Count; ++i) {
                        if (wall_plane_across(v, tris[umbrella[i]], umbrella[i], edgeInc, workVerts, faceNormals, side, d, out Vector3d n, out double rhs)
                            && !clip_corner(n, rhs, clipEps, outerKind))
                            return false;
                    }
                    used = poly.CollectUsedVertexIndices();
                }
                cutBackCorners++;
            } else if (shell && openSheet) {
                // (#3278) DoubleSided of an open sheet: the same long flat tip that ends before it reaches the box. No solid absorbs it, so it ends at the natural miter here too. Not above
                // MiterLimit: the corners of a bevel cap rightly lie a little beyond the limit
                double natural = hasBackStop ? natural_miter(normals) : double.PositiveInfinity;
                int verts = poly.Verts.Count;
                if (natural < miterLimit && !cut_tips(poly, natural * tipFactor, clip_corner, clipEps, outerKind))
                    return false;
                // The natural miter says nothing about a saddle, nor where a sliver with a stray normal lies among the faces. A tip that comes out on the other side of a face of the vertex is
                // wrong in any case: it ends at the longest miter of the ridges of the vertex
                double ridge = longest_ridge_miter(v, umbrella, tris, edgeInc, workVerts, faceNormals, side);
                if (ridge < miterLimit && !cut_tips(poly, ridge * tipFactor, clip_corner, clipEps, outerKind, through: normals))
                    return false;
                if (poly.Verts.Count > verts) tipCuts++;   // (a clip only adds vertices)
                used = poly.CollectUsedVertexIndices();
                if (used.Count < 4)
                    return false;
            }

            // 6. Final symmetric bevel clamp for corners that did not already receive a bevel cap in Step 3:
            //    clip all protruding directions exceeding MiterLimit simultaneously.
            if (!appliedBevelCap) {
                double clampThresh = miterLimit * (1.0 + 1e-5);
                var clipDirs = new List<Vector3d>(4);
                for (int i = 0; i < used.Count; ++i) {
                    Vector3d p = poly.Verts[used[i]];
                    double plen = p.Length;
                    if (plen > clampThresh)
                        add_unique_dir(clipDirs, p / plen);
                }
                for (int i = 0; i < clipDirs.Count; ++i) {
                    if (!clip_corner(clipDirs[i], miterLimit, clipEps, outerKind))
                        return false;
                }
            }

            if (absOps != null) {
                var ab = ConvexPolyhedron.CreateBox(B * d, trackKinds: outTriKinds != null, initialKind: outerKind);
                for (int i = 0; i < ab.Verts.Count; ++i) ab.Verts[i] = ab.Verts[i] + vPos;
                bool okAbs = true;
                foreach (var op in absOps) {
                    double off = double.IsNaN(op.abs) ? op.rhs * d : op.abs;
                    if (!ab.Clip(op.n, vPos, off, op.eps * d, op.kind)) { okAbs = false; break; }
                }
                if (okAbs)
                    return ab.EmitScaled(dst, Vector3d.Zero, 1.0, ref nonPositivePolyhedron, minVol6: 1e-12 * d * d * d, outTriKinds: outTriKinds,
                        dropOctree: dropOctree, droppedByOctree: out droppedByOctree);
            }
            return poly.EmitScaled(dst, vPos, d, ref nonPositivePolyhedron, minVol6: 1e-12, outTriKinds: outTriKinds,
                dropOctree: dropOctree, droppedByOctree: out droppedByOctree);
        }

        /// <summary>
        /// (#2363) The offset plane (in units of d, relative to v) of the face across the edge opposite to v in the triangle f, if that edge is a manifold edge and v lies on the inner side of
        /// the face (a ridge as seen from the offset side): the offset of the solid near v ends there. Cutting a corner with it cannot open a gap: v lies on or below the face, so every
        /// point within 1 of v satisfies the plane.
        /// </summary>
        internal static bool ridge_plane_across(int v, Index3i f, int tri, Dictionary<long, List<HalfEdgeInc>> edgeInc, Vector3d[] workVerts, Vector3d[] faceNormals, double side, double d,
            out Vector3d n, out double rhs)
        {
            n = Vector3d.Zero;
            rhs = 0;
            int a = f.a == v ? f.b : f.a, b = f.c == v ? f.b : f.c;
            Vector3d da = workVerts[a] - workVerts[v], db = workVerts[b] - workVerts[v];
            if (!edgeInc.TryGetValue(edge_key(a, b), out var inc) || inc.Count != 2)
                return false;
            n = side * faceNormals[inc[0].tri == tri ? inc[1].tri : inc[0].tri];
            double height = Math.Max(n.Dot(da), n.Dot(db)) / d;
            rhs = 1.0 + height;
            return height >= 0 && n.LengthSquared > 0.5;
        }

        /// <summary>
        /// (#2363) The flush rim plane (in units of d, relative to v) of the triangle f if its edge opposite to v is a boundary edge: normal to the edge in the plane of the face, away from v.
        /// None if a vertex of the umbrella lies beyond it (a reflex rim: the plane would cut into the sheet's own offset there).
        /// </summary>
        internal static bool rim_plane_across(int v, Index3i f, List<int> umbrella, List<Index3i> tris, Dictionary<long, List<HalfEdgeInc>> edgeInc, Vector3d[] workVerts, Vector3d faceNormal, double d,
            out Vector3d n, out double rhs, out bool reflex)
        {
            n = Vector3d.Zero;
            rhs = 0;
            reflex = false;
            int a = f.a == v ? f.b : f.a, b = f.c == v ? f.b : f.c;
            if (!edgeInc.TryGetValue(edge_key(a, b), out var inc) || inc.Count != 1)
                return false;
            Vector3d da = workVerts[a] - workVerts[v], db = workVerts[b] - workVerts[v];
            if (!safe_normalize(db - da, out Vector3d along, out _) || !safe_normalize(faceNormal.Cross(along), out n, out _))
                return false;
            if (n.Dot(da) + n.Dot(db) < 0)
                n = -n;
            double far = Math.Max(n.Dot(da), n.Dot(db));
            rhs = far / d;
            if (!(rhs >= 0))
                return false;
            for (int i = 0; i < umbrella.Count; ++i) {
                for (int k = 0; k < 3; ++k) {
                    Vector3d w = workVerts[tris[umbrella[i]][k]] - workVerts[v];
                    if (n.Dot(w) - far > 1e-6 * w.Length) {
                        reflex = true;
                        return false;
                    }
                }
            }
            return true;
        }

        /// <summary> the boundary edges, and which connected part of the mesh each vertex belongs to </summary>
        sealed class OpenRims
        {
            public readonly List<HalfEdgeInc> Edges;
            readonly int[] parent;

            public OpenRims(List<HalfEdgeInc> edges, List<Index3i> tris, int vertexCount)
            {
                Edges = edges;
                parent = new int[vertexCount];
                for (int i = 0; i < vertexCount; ++i)
                    parent[i] = i;
                for (int i = 0; i < tris.Count; ++i) {
                    dsu_union(parent, tris[i].a, tris[i].b);
                    dsu_union(parent, tris[i].b, tris[i].c);
                }
            }

            public bool SamePart(int v, int w) => dsu_find(parent, v) == dsu_find(parent, w);
        }

        /// <summary>
        /// (#2363) DoubleSided: cuts the corner of v flush with every rim edge of its sheet that lies within its reach (in units of d), also beyond the triangles of its umbrella: past the rim it
        /// would stand out of the shell, and without the corner a slit stays open down to the sheet. The rim of another sheet is not the end of this one. An edge whose sheet does not lie on the
        /// side of v (a rim that turns back, or the far side of a hole) cuts nothing, its plane would leave a slit too.
        /// </summary>
        static bool clip_at_near_rims(int v, OpenRims rims, Vector3d[] workVerts, Vector3d[] faceNormals, double d, double reach, ClipCorner clip, double eps, byte kind)
        {
            double r = CutTipsTolerance * reach * d;
            for (int i = 0; i < rims.Edges.Count; ++i) {
                HalfEdgeInc e = rims.Edges[i];
                Vector3d a = workVerts[e.u] - workVerts[v], b = workVerts[e.v] - workVerts[v];
                if (new Segment3d(a, b).DistanceSquared(Vector3d.Zero) > r * r || !rims.SamePart(e.u, v))
                    continue;
                if (!safe_normalize(b - a, out Vector3d along, out _) || !safe_normalize(faceNormals[e.tri].Cross(along), out Vector3d n, out _))
                    continue;
                if (n.Dot(workVerts[e.opp] - workVerts[e.u]) > 0)
                    n = -n;
                double rhs = Math.Max(n.Dot(a), n.Dot(b)) / d;
                if (rhs > 0 && !clip(n, rhs, eps, kind))
                    return false;
            }
            return true;
        }

        /// <summary>
        /// (#2363) The counterpart of <see cref="ridge_plane_across"/> for a valley (v lies above the face across, as seen from this side): the offset plane of that face on its other side, in
        /// units of d, relative to v. Every point within 1 of v satisfies it.
        /// </summary>
        internal static bool wall_plane_across(int v, Index3i f, int tri, Dictionary<long, List<HalfEdgeInc>> edgeInc, Vector3d[] workVerts, Vector3d[] faceNormals, double side, double d,
            out Vector3d n, out double rhs)
        {
            n = Vector3d.Zero;
            rhs = 0;
            int a = f.a == v ? f.b : f.a, b = f.c == v ? f.b : f.c;
            Vector3d da = workVerts[a] - workVerts[v], db = workVerts[b] - workVerts[v];
            if (!edgeInc.TryGetValue(edge_key(a, b), out var inc) || inc.Count != 2)
                return false;
            n = -side * faceNormals[inc[0].tri == tri ? inc[1].tri : inc[0].tri];
            double depth = Math.Max(n.Dot(da), n.Dot(db)) / d;
            rhs = 1.0 + depth;
            return depth > 0 && n.LengthSquared > 0.5;
        }

        /// <summary>
        /// (#2363) The natural miter length of a corner in units of d: 1 / cos of the smallest cone around the (unit) face normals, eg sqrt(2) at a right-angled edge and sqrt(3) at a cube corner.
        /// The common point of three planes with nearly coplanar normals lies much farther out, but no face needs it. 1 if no open half space holds all normals (a saddle has no miter).
        /// The smallest cone is found like a smallest enclosing circle: it is held by two or three of the normals.
        /// </summary>
        internal static double natural_miter(List<Vector3d> normals)
        {
            const double inside = 1e-12;
            Vector3d axis = normals[0];
            double cos = 1.0;
            void hold(Vector3d a) { if (safe_normalize(a, out Vector3d u, out _)) axis = u; }
            for (int i = 1; i < normals.Count; ++i) {
                if (axis.Dot(normals[i]) >= cos - inside) continue;
                axis = normals[i];
                cos = 1.0;
                for (int j = 0; j < i; ++j) {
                    if (axis.Dot(normals[j]) >= cos - inside) continue;
                    hold(normals[i] + normals[j]);
                    cos = axis.Dot(normals[i]);
                    for (int k = 0; k < j; ++k) {
                        if (axis.Dot(normals[k]) >= cos - inside) continue;
                        Vector3d a = (normals[j] - normals[i]).Cross(normals[k] - normals[i]);
                        hold(a.Dot(normals[i]) < 0 ? -a : a);
                        cos = axis.Dot(normals[i]);
                    }
                }
            }
            for (int i = 0; i < normals.Count; ++i)
                cos = Math.Min(cos, axis.Dot(normals[i]));
            return cos > 0 ? 1.0 / cos : 1.0;
        }

        const double CutTipsTolerance = 1.005;      // (a corner may be longer than its reach by this factor after cut_tips)

        delegate bool ClipCorner(Vector3d n, double rhs, double eps, byte kind);

        /// <summary>
        /// (#3278) The longest miter length (in units of d) of the edges of v that are ridges as seen from this side: sqrt(2 / (1 + n0 . n1)), 1 if there is none.
        /// </summary>
        internal static double longest_ridge_miter(int v, List<int> umbrella, List<Index3i> tris, Dictionary<long, List<HalfEdgeInc>> edgeInc, Vector3d[] workVerts, Vector3d[] faceNormals, double side)
        {
            double minCos = 1.0;
            for (int i = 0; i < umbrella.Count; ++i) {
                Index3i f = tris[umbrella[i]];
                for (int k = 0; k < 3; ++k) {
                    if (f[k] == v || !edgeInc.TryGetValue(edge_key(v, f[k]), out var inc) || inc.Count != 2) continue;
                    if (side * faceNormals[inc[0].tri].Dot(workVerts[inc[1].opp] - workVerts[v]) > 0) continue;
                    minCos = Math.Min(minCos, faceNormals[inc[0].tri].Dot(faceNormals[inc[1].tri]));
                }
            }
            return Math.Sqrt(2.0 / Math.Max(1e-12, 1.0 + minCos));
        }

        /// <summary>
        /// cuts the corner's vertices that lie farther than <paramref name="reach"/> (&gt;= 1) from v, the farthest first, each with the plane at that distance across its direction: the ball of
        /// radius 1 around v is kept. With <paramref name="through"/> only the vertices more than 1 below one of these face planes
        /// </summary>
        static bool cut_tips(ConvexPolyhedron poly, double reach, ClipCorner clip, double eps, byte kind, List<Vector3d> through = null)
        {
            const int MaxTipCuts = 40;
            for (int k = 0; k < MaxTipCuts; ++k) {
                var used = poly.CollectUsedVertexIndices();
                Vector3d tip = Vector3d.Zero;
                for (int i = 0; i < used.Count; ++i)
                    if (poly.Verts[used[i]].LengthSquared > tip.LengthSquared && (through == null || is_below_a_face(through, poly.Verts[used[i]]))) tip = poly.Verts[used[i]];
                double len = tip.Length;
                if (!(len > reach * CutTipsTolerance))
                    return true;
                if (!clip(tip / len, reach, eps, kind))
                    return false;
            }
            return true;
        }

        /// <summary> (#3278) true if the closed mesh is a solid with winding number 0 or 1 everywhere: no overlapping, nested or inside-out shell </summary>
        bool is_clean_solid(DMesh3 mesh)
        {
            var check = new ExactMeshBoolean(mesh, new DMesh3(), ExactMeshBoolean.Operations.Union) {
                SafeRounding = false,
                AllowOpenMeshes = false,
                CountInsideOutCells = true,
                RetainClassification = true,
                SkipMeshOutput = true,
                MaxPieces = MaxPieces,
                CellGraphMinMeshes = CellGraphMinMeshes,
                CellGraphMinPatches = CellGraphMinPatches,
                Cancellation = Cancellation
            };
            return check.Compute()
                && !(check.InsideOutCellsOfInput != null && check.InsideOutCellsOfInput[0] > 0) && check.InsideOutUndecided == 0
                && !(check.WindingOutsideZeroOneOfInput != null && check.WindingOutsideZeroOneOfInput[0]);
        }

        static DMesh3 appended(DMesh3 a, DMesh3 b)
        {
            var both = new DMesh3(a);
            MeshEditor.Append(both, b);
            return both;
        }

        // (#3278) for each triangle whether its edge-connected part has an edge with an odd number of valid faces; null if no part has one. part: the part of each valid triangle
        static bool[] find_open_parts(int nv, List<Index3i> tris, bool[] faceValid, out int[] part)
        {
            int nt = tris.Count;
            part = new int[nt];
            for (int t = 0; t < nt; ++t) part[t] = t;
            var edges = new Dictionary<long, (int tri, int count)>(PairKeys.Comparer);
            for (int t = 0; t < nt; ++t) {
                if (!faceValid[t]) continue;
                for (int k = 0; k < 3; ++k) {
                    long key = edge_key(tris[t][k], tris[t][(k + 1) % 3]);
                    if (edges.TryGetValue(key, out var e)) {
                        dsu_union(part, e.tri, t);
                        edges[key] = (e.tri, e.count + 1);
                    } else {
                        edges[key] = (t, 1);
                    }
                }
            }
            bool any = false;
            var openRoot = new bool[nt];
            foreach (var e in edges.Values)
                if ((e.count & 1) != 0) {
                    openRoot[dsu_find(part, e.tri)] = true;
                    any = true;
                }
            if (!any) return null;
            var open = new bool[nt];
            for (int t = 0; t < nt; ++t) {
                part[t] = dsu_find(part, t);
                open[t] = openRoot[part[t]];
            }
            return open;
        }

        // the mesh of the valid triangles of the closed parts (null if there are none), and the box of each such part
        static DMesh3 collect_solids(Vector3d[] verts, List<Index3i> tris, bool[] faceValid, bool[] openPart, int[] part, out List<Index3i> solidTris, out List<AxisAlignedBox3d> bounds)
        {
            solidTris = new List<Index3i>();
            bounds = new List<AxisAlignedBox3d>();
            var mesh = new DMesh3();
            var map = new Dictionary<int, int>();
            var boxOf = new Dictionary<int, int>();
            for (int t = 0; t < tris.Count; ++t) {
                if (!faceValid[t] || openPart[t]) continue;
                Index3i f = tris[t];
                solidTris.Add(f);
                if (!boxOf.TryGetValue(part[t], out int bi)) {
                    boxOf[part[t]] = bi = bounds.Count;
                    bounds.Add(AxisAlignedBox3d.Empty);
                }
                AxisAlignedBox3d box = bounds[bi];
                var g = new Index3i();
                for (int k = 0; k < 3; ++k) {
                    if (!map.TryGetValue(f[k], out int m)) map[f[k]] = m = mesh.AppendVertex(verts[f[k]]);
                    g[k] = m;
                    box.Contain(verts[f[k]]);
                }
                bounds[bi] = box;
                if (mesh.AppendTriangle(g) < 0)
                    mesh.AppendTriangle(mesh.AppendVertex(verts[f.a]), mesh.AppendVertex(verts[f.b]), mesh.AppendVertex(verts[f.c]));
            }
            return solidTris.Count > 0 ? mesh : null;
        }

        // appends the polyhedra of the open parts; with bounds only those whose box meets one of these boxes (one that lies outside every solid changes nothing in the inner operand)
        static void append_open_polyhedra(DMesh3 dst, List<byte> dstKinds, DMesh3 src, List<byte> srcKinds, List<AxisAlignedBox3d> bounds)
        {
            bool[] take = null;
            int[] root = null;
            if (bounds != null) {
                root = new int[src.MaxVertexID];
                for (int v = 0; v < root.Length; ++v) root[v] = v;
                foreach (Index3i t in src.Triangles()) { dsu_union(root, t.a, t.b); dsu_union(root, t.b, t.c); }
                var box = new AxisAlignedBox3d[root.Length];
                for (int v = 0; v < box.Length; ++v) box[v] = AxisAlignedBox3d.Empty;
                for (int v = 0; v < root.Length; ++v) { root[v] = dsu_find(root, v); box[root[v]].Contain(src.GetVertex(v)); }
                take = new bool[root.Length];
                for (int v = 0; v < root.Length; ++v)
                    for (int b = 0; root[v] == v && b < bounds.Count && !take[v]; ++b)
                        take[v] = bounds[b].Intersects(box[v]);
            }
            var map = new int[src.MaxVertexID];
            for (int v = 0; v < map.Length; ++v)
                map[v] = take == null || take[root[v]] ? dst.AppendVertex(src.GetVertex(v)) : -1;
            for (int t = 0; t < src.MaxTriangleID; ++t) {
                Index3i f = src.GetTriangle(t);
                if (map[f.a] < 0) continue;
                dst.AppendTriangle(map[f.a], map[f.b], map[f.c]);
                if (dstKinds != null) dstKinds.Add(srcKinds[t]);
            }
        }

        static bool is_below_a_face(List<Vector3d> normals, Vector3d p)
        {
            for (int i = 0; i < normals.Count; ++i)
                if (normals[i].Dot(p) < -1.0 - 1e-6)
                    return true;
            return false;
        }

        static double max_reach(ConvexPolyhedron poly, List<int> used)
        {
            double max = 0;
            for (int i = 0; i < used.Count; ++i)
                max = Math.Max(max, poly.Verts[used[i]].Length);
            return max;
        }

        static bool reaches_box(ConvexPolyhedron poly, List<int> used, double boundLimit)
        {
            for (int i = 0; i < used.Count; ++i) {
                Vector3d p = poly.Verts[used[i]];
                if (Math.Abs(p.x) >= boundLimit || Math.Abs(p.y) >= boundLimit || Math.Abs(p.z) >= boundLimit)
                    return true;
            }
            return false;
        }

        static void add_unique_dir(List<Vector3d> dirs, Vector3d u)
        {
            for (int i = 0; i < dirs.Count; ++i) {
                if (dirs[i].Dot(u) > CoplanarDotThreshold)
                    return;
            }
            dirs.Add(u);
        }

        static bool rim_cuts_umbrella(Vector3d rimOut, int v, Vector3d vPos, List<int> umbrella,
            Vector3d[] workVerts, List<Index3i> tris)
        {
            for (int i = 0; i < umbrella.Count; ++i) {
                Index3i f = tris[umbrella[i]];
                for (int k = 0; k < 3; ++k) {
                    int w = f[k];
                    // Stryker disable once Statement: for w == v the difference is zero, safe_normalize fails and the condition below is false
                    if (w == v) continue;
                    if (safe_normalize(workVerts[w] - vPos, out Vector3d diffUnit, out _) && rimOut.Dot(diffUnit) > 1e-6)
                        return true;
                }
            }
            return false;
        }

        static bool is_true_outer_apex(List<Vector3d> normals, List<(Vector3d n, double rhs)> planes, Vector3d p)
        {
            for (int i = 0; i < normals.Count; ++i) {
                if (normals[i].Dot(p) <= 1e-9)
                    return false;
            }
            int active = 0;
            for (int i = 0; i < planes.Count; ++i) {
                if (Math.Abs(planes[i].n.Dot(p) - planes[i].rhs) <= 1e-4) {
                    if (++active >= 3)
                        return true;
                }
            }
            return false;
        }

        static bool try_strict_cone_axis(List<Vector3d> normals, Vector3d candidate, out Vector3d axis)
        {
            axis = Vector3d.Zero;
            double len = candidate.Length;
            if (!(len > 1e-9) || !MathUtil.IsFinite(len))
                return false;
            Vector3d u = candidate / len;
            for (int i = 0; i < normals.Count; ++i) {
                if (u.Dot(normals[i]) <= 1e-9)
                    return false;
            }
            axis = u;
            return true;
        }

        static void add_unique_edge_plane(List<(Vector3d dir, double rhs, double maxLenNorm)> edgePlanes,
            Vector3d vPos, Vector3d otherPos, double d, double maxOverlap)
        {
            if (!safe_normalize(otherPos - vPos, out Vector3d dir, out double len))
                return;
            double lenNorm = len / d;
            double overlap = maxOverlap > 0 ? Math.Min(maxOverlap, 0.25 * lenNorm) : 0.0;
            for (int i = 0; i < edgePlanes.Count; ++i) {
                if (edgePlanes[i].dir.Dot(dir) > CoplanarDotThreshold) {
                    double rhs = Math.Min(edgePlanes[i].rhs, overlap);
                    double ml = Math.Min(edgePlanes[i].maxLenNorm, lenNorm);
                    edgePlanes[i] = (edgePlanes[i].dir, rhs, ml);
                    return;
                }
            }
            edgePlanes.Add((dir, overlap, lenNorm));
        }

        static void add_unique_plane_norm(List<(Vector3d n, double rhs)> planes, Vector3d n, double rhs)
        {
            for (int i = 0; i < planes.Count; ++i) {
                if (planes[i].n.Dot(n) > CoplanarDotThreshold && Math.Abs(planes[i].rhs - rhs) <= 1e-9)
                    return;
            }
            planes.Add((n, rhs));
        }

        /// <summary>
        /// Indexed convex polyhedron with watertight Sutherland-Hodgman half-space clipping.
        /// Every edge cut is cached by canonical undirected vertex-index pair (min(u,v), max(u,v)), the cap
        /// face chains exact unmatched reversed half-edges, and EmitScaled verifies exact closed edge balance
        /// before appending to dst.
        /// </summary>
        internal sealed class ConvexPolyhedron
        {
            public readonly List<Vector3d> Verts;
            public List<List<int>> Faces;
            public List<byte> FaceKinds;
            /// <summary> after a Clip that returned false: every vertex was outside the plane (the polyhedron is empty), not a numerical failure of the cap loops </summary>
            public bool LastClipAllOutside;

            ConvexPolyhedron(List<Vector3d> verts, List<List<int>> faces, List<byte> faceKinds = null)
            {
                Verts = verts;
                Faces = faces;
                FaceKinds = faceKinds;
            }

            public static ConvexPolyhedron CreateBox(double b, bool trackKinds = false, byte initialKind = 0)
            {
                var v = new List<Vector3d>(16) {
                    new Vector3d(-b, -b, -b), // 0
                    new Vector3d( b, -b, -b), // 1
                    new Vector3d( b,  b, -b), // 2
                    new Vector3d(-b,  b, -b), // 3
                    new Vector3d(-b, -b,  b), // 4
                    new Vector3d( b, -b,  b), // 5
                    new Vector3d( b,  b,  b), // 6
                    new Vector3d(-b,  b,  b)  // 7
                };
                var f = new List<List<int>>(12) {
                    new List<int> { 0, 3, 2, 1 }, // -z
                    new List<int> { 4, 5, 6, 7 }, // +z
                    new List<int> { 0, 1, 5, 4 }, // -y
                    new List<int> { 3, 7, 6, 2 }, // +y
                    new List<int> { 0, 4, 7, 3 }, // -x
                    new List<int> { 1, 2, 6, 5 }  // +x
                };
                List<byte> kinds = trackKinds ? new List<byte>(12) { initialKind, initialKind, initialKind, initialKind, initialKind, initialKind } : null;
                return new ConvexPolyhedron(v, f, kinds);
            }

            /// <summary>
            /// Builds an indexed closed convex prism directly in work coordinates along (pa -> pb), starting end caps
            /// at vertex 0 / k (matching unclipped emit_edge_wedge) and orienting side-quad starting vertices so fan
            /// triangulation from face[0] matches append_canonical_quad.
            /// </summary>
            public static ConvexPolyhedron CreateExtrudedPrism(Vector3d pa, Vector3d pb, List<Vector3d> profile,
                int idA, int idB, bool isNegSide)
            {
                int k = profile.Count;
                var ptsA = new Vector3d[k];
                var ptsB = new Vector3d[k];
                for (int i = 0; i < k; ++i) { ptsA[i] = pa + profile[i]; ptsB[i] = pb + profile[i]; }
                return CreateExtrudedPrism(ptsA, ptsB, idA, idB, isNegSide);
            }

            /// <summary> the extruded prism through the given end-cap polygons (the points at pa and at pb, each [0, face 1, ..., face 2]) </summary>
            public static ConvexPolyhedron CreateExtrudedPrism(Vector3d[] ptsA, Vector3d[] ptsB, int idA, int idB, bool isNegSide)
            {
                int k = ptsA.Length;
                var v = new List<Vector3d>(2 * k + 8);
                for (int i = 0; i < k; ++i) v.Add(ptsA[i]);
                for (int i = 0; i < k; ++i) v.Add(ptsB[i]);

                var f = new List<List<int>>(k + 2);
                // Start cap at pa (clockwise around +edgeDir => outward -edgeDir), starting at vertex 0 so
                // EmitScaled's fan from face[0] uses the exact same (0, i+1, i) diagonals as unclipped
                // emit_edge_wedge and capB (#2363 Cause 1: avoids crossing diagonals on ~0.5-ulp non-coplanar caps).
                var capA = new List<int>(k);
                capA.Add(0);
                for (int i = k - 1; i >= 1; --i) capA.Add(i);
                f.Add(capA);
                // End cap at pb (CCW around +edgeDir => outward +edgeDir)
                var capB = new List<int>(k);
                for (int i = 0; i < k; ++i) capB.Add(k + i);
                f.Add(capB);
                // Side quads (outward), rotated so fan from face[0] uses the exact canonical diagonal of append_canonical_quad:
                //   append_canonical_quad(a0, b0, b1, a1, aId, bId) uses diagonal (a0, b1) if aId < bId else (b0, a1).
                for (int i = 0; i < k; ++i) {
                    int j = (i + 1) % k;
                    if (i == 0 && isNegSide) {
                        // Matches append_canonical_quad(va[1], vb[1], vb[0], va[0], idA, idB)
                        f.Add(idA < idB ? new List<int> { 1, k + 1, k, 0 } : new List<int> { 0, 1, k + 1, k });
                    } else if (i == k - 1) {
                        if (isNegSide) {
                            // Matches append_canonical_quad(vb[k-1], va[k-1], va[0], vb[0], idB, idA)
                            f.Add(idB < idA ? new List<int> { 0, k, 2 * k - 1, k - 1 } : new List<int> { k - 1, 0, k, 2 * k - 1 });
                        } else {
                            // Matches append_canonical_quad(va[0], vb[0], vb[k-1], va[k-1], idA, idB)
                            f.Add(idA < idB ? new List<int> { 0, k, 2 * k - 1, k - 1 } : new List<int> { k, 2 * k - 1, k - 1, 0 });
                        }
                    } else {
                        // Matches append_canonical_quad(vb[i], va[i], va[j], vb[j], idB, idA)
                        f.Add(idB < idA ? new List<int> { k + i, i, j, k + j } : new List<int> { i, j, k + j, k + i });
                    }
                }
                return new ConvexPolyhedron(v, f);
            }

            public bool Clip(Vector3d n, double rhs, double eps, byte capKind = 0)
            {
                return Clip(n, Vector3d.Zero, rhs, eps, capKind);
            }

            /// <summary> <paramref name="lift"/> (optional, one value per vertex, linear over the polyhedron): added to the plane's offset at that vertex, which tilts the plane </summary>
            public bool Clip(Vector3d n, Vector3d planeOrigin, double planeOffset, double eps, byte capKind = 0, double[] lift = null)
            {
                int nv = Verts.Count;
                var dist = new double[nv];
                var side = new sbyte[nv]; // -1 inside, 0 on plane, +1 outside
                bool anyOutside = false, anyInside = false;
                bool hasOrigin = planeOrigin != Vector3d.Zero;
                double rhs = hasOrigin ? n.Dot(planeOrigin) + planeOffset : planeOffset;

                var used = new bool[nv];
                for (int fi = 0; fi < Faces.Count; ++fi) {
                    var face = Faces[fi];
                    for (int i = 0; i < face.Count; ++i)
                        used[face[i]] = true;
                }
                for (int i = 0; i < nv; ++i) {
                    if (!used[i]) continue;
                    double d = hasOrigin ? n.Dot(Verts[i] - planeOrigin) - planeOffset : n.Dot(Verts[i]) - planeOffset;
                    if (lift != null) d -= lift[i];
                    dist[i] = d;
                    if (d > eps) { side[i] = 1; anyOutside = true; }
                    else if (d < -eps) { side[i] = -1; anyInside = true; }
                    else { side[i] = 0; }
                }

                LastClipAllOutside = false;
                if (!anyOutside)
                    return true;
                if (!anyInside) {
                    Faces.Clear();
                    if (FaceKinds != null) FaceKinds.Clear();
                    LastClipAllOutside = true;
                    return false;
                }

                var edgeSplit = new Dictionary<long, int>(PairKeys.Comparer);
                var nextFaces = new List<List<int>>(Faces.Count + 1);
                List<byte> nextFaceKinds = FaceKinds != null ? new List<byte>(Faces.Count + 1) : null;
                var planeEdges = new HashSet<long>(PairKeys.Comparer);
                var planeEdgeList = new List<(int a, int b)>();

                for (int fi = 0; fi < Faces.Count; ++fi) {
                    var face = Faces[fi];
                    int m = face.Count;
                    var clipped = new List<int>(m + 1);
                    bool hasStrictlyInside = false;
                    for (int i = 0; i < m; ++i) {
                        int u = face[i];
                        int v = face[(i + 1) % m];
                        sbyte su = side[u];
                        sbyte sv = side[v];
                        if (su <= 0) {
                            clipped.Add(u);
                            if (su < 0) hasStrictlyInside = true;
                        }
                        if ((su < 0 && sv > 0) || (su > 0 && sv < 0)) {
                            int mid = lift == null || (lift[u] == 0.0 && lift[v] == 0.0) ? get_or_create_split(u, v, n, rhs, dist, edgeSplit)
                                : get_or_create_split(u, v, Vector3d.Zero, 0.0, dist, edgeSplit);   // (off the unlifted plane: no coordinate of an axis-parallel plane to snap to)
                            clipped.Add(mid);
                        }
                    }

                    int write = 0;
                    for (int i = 0; i < clipped.Count; ++i) {
                        if (write == 0 || clipped[i] != clipped[write - 1])
                            clipped[write++] = clipped[i];
                    }
                    if (write > 1 && clipped[write - 1] == clipped[0])
                        write--;
                    if (write < clipped.Count)
                        clipped.RemoveRange(write, clipped.Count - write);

                    if (clipped.Count < 3 || !hasStrictlyInside)
                        continue;

                    nextFaces.Add(clipped);
                    if (nextFaceKinds != null) nextFaceKinds.Add(FaceKinds[fi]);
                    for (int i = 0; i < clipped.Count; ++i) {
                        int a = clipped[i];
                        int b = clipped[(i + 1) % clipped.Count];
                        bool aOn = a >= nv || side[a] == 0;
                        bool bOn = b >= nv || side[b] == 0;
                        if (aOn && bOn) {
                            long dk = dir_edge_key(a, b);
                            if (planeEdges.Add(dk))
                                planeEdgeList.Add((a, b));
                        }
                    }
                }

                var capNext = new Dictionary<int, int>();
                var capStarts = new List<int>();
                for (int i = 0; i < planeEdgeList.Count; ++i) {
                    int a = planeEdgeList[i].a;
                    int b = planeEdgeList[i].b;
                    if (!planeEdges.Contains(dir_edge_key(b, a))) {
                        if (capNext.ContainsKey(b)) {
                            Faces.Clear();
                            if (FaceKinds != null) FaceKinds.Clear();
                            return false;
                        }
                        capNext[b] = a;
                        capStarts.Add(b);
                    }
                }

                if (capStarts.Count < 3) {
                    Faces.Clear();
                    if (FaceKinds != null) FaceKinds.Clear();
                    return false;
                }

                capStarts.Sort();
                var usedCap = new HashSet<int>();
                for (int i = 0; i < capStarts.Count; ++i) {
                    int start = capStarts[i];
                    if (usedCap.Contains(start)) continue;
                    var loop = new List<int>(capStarts.Count);
                    int cur = start;
                    int guard = capStarts.Count + 2;
                    while (guard-- > 0 && !usedCap.Contains(cur) && capNext.TryGetValue(cur, out int nxt)) {
                        usedCap.Add(cur);
                        loop.Add(cur);
                        cur = nxt;
                        if (cur == start)
                            break;
                    }
                    if (cur != start || loop.Count < 3) {
                        Faces.Clear();
                        if (FaceKinds != null) FaceKinds.Clear();
                        return false;
                    }
                    nextFaces.Add(loop);
                    if (nextFaceKinds != null) nextFaceKinds.Add(capKind);
                }
                if (usedCap.Count != capStarts.Count) {
                    Faces.Clear();
                    if (FaceKinds != null) FaceKinds.Clear();
                    return false;
                }

                Faces = nextFaces;
                if (FaceKinds != null) FaceKinds = nextFaceKinds;
                return Faces.Count >= 4;
            }

            int get_or_create_split(int u, int v, Vector3d n, double rhs, double[] dist, Dictionary<long, int> edgeSplit)
            {
                int lo = u < v ? u : v;
                int hi = u < v ? v : u;
                long key = ((long)lo << 32) | (uint)hi;
                if (edgeSplit.TryGetValue(key, out int existing))
                    return existing;
                double dLo = dist[lo];
                double dHi = dist[hi];
                double denom = dLo - dHi;
                Vector3d p;
                if (Math.Abs(dLo) <= Math.Abs(dHi)) {
                    double t = denom != 0 ? MathUtil.Clamp(dLo / denom, 0.0, 1.0) : 0.5;
                    p = Verts[lo] + t * (Verts[hi] - Verts[lo]);
                } else {
                    double t = denom != 0 ? MathUtil.Clamp(-dHi / denom, 0.0, 1.0) : 0.5;
                    p = Verts[hi] + t * (Verts[lo] - Verts[hi]);
                }
                if (Math.Abs(n.x) == 1.0 && n.y == 0.0 && n.z == 0.0) p.x = rhs * n.x;
                else if (Math.Abs(n.y) == 1.0 && n.x == 0.0 && n.z == 0.0) p.y = rhs * n.y;
                else if (Math.Abs(n.z) == 1.0 && n.x == 0.0 && n.y == 0.0) p.z = rhs * n.z;
                int id = Verts.Count;
                Verts.Add(p);
                edgeSplit[key] = id;
                return id;
            }

            public List<int> CollectUsedVertexIndices()
            {
                var set = new HashSet<int>();
                for (int fi = 0; fi < Faces.Count; ++fi) {
                    var face = Faces[fi];
                    for (int i = 0; i < face.Count; ++i)
                        set.Add(face[i]);
                }
                var list = new List<int>(set);
                list.Sort();
                return list;
            }

            public bool EmitScaled(DMesh3 dst, Vector3d origin, double scale, double minVol6 = 1e-12)
            {
                bool ignored = false;
                return EmitScaled(dst, origin, scale, ref ignored, minVol6);
            }

            public bool EmitScaled(DMesh3 dst, Vector3d origin, double scale, ref bool nonPositivePolyhedron, double minVol6 = 1e-12, List<byte> outTriKinds = null)
            {
                return EmitScaled(dst, origin, scale, ref nonPositivePolyhedron, minVol6, outTriKinds, null, out _);
            }

            public bool EmitScaled(DMesh3 dst, Vector3d origin, double scale, ref bool nonPositivePolyhedron, double minVol6, List<byte> outTriKinds,
                CertifiedOctree dropOctree, out bool droppedByOctree)
            {
                droppedByOctree = false;
                if (Faces.Count < 4)
                    return false;

                var edgeBalance = new Dictionary<long, int>(Faces.Count * 4, PairKeys.Comparer);
                for (int fi = 0; fi < Faces.Count; ++fi) {
                    var face = Faces[fi];
                    for (int i = 0; i < face.Count; ++i) {
                        int a = face[i], b = face[(i + 1) % face.Count];
                        long key = a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;
                        edgeBalance.TryGetValue(key, out int bal);
                        edgeBalance[key] = bal + (a < b ? 1 : -1);
                    }
                }
                foreach (var kv in edgeBalance) {
                    if (kv.Value != 0)
                        return false;
                }

                double vol6 = 0;
                Vector3d anchor = Verts[Faces[0][0]];
                for (int fi = 0; fi < Faces.Count; ++fi) {
                    var face = Faces[fi];
                    Vector3d a = Verts[face[0]] - anchor;
                    for (int i = 1; i < face.Count - 1; ++i)
                        vol6 += a.Cross(Verts[face[i]] - anchor).Dot(Verts[face[i + 1]] - anchor);
                }
                if (!(vol6 > minVol6))
                    return false;

                if (dropOctree != null && try_drop_convex_poly_by_octree(dropOctree, this, origin, scale)) {
                    droppedByOctree = true;
                    return true;
                }

                int firstTri = dst.MaxTriangleID;
                var vmap = new int[Verts.Count];
                for (int i = 0; i < vmap.Length; ++i) vmap[i] = -1;
                for (int fi = 0; fi < Faces.Count; ++fi) {
                    var face = Faces[fi];
                    byte fk = FaceKinds != null && fi < FaceKinds.Count ? FaceKinds[fi] : (byte)OffsetPrimitiveKind.CornerOuter;
                    int v0 = get_dst_vert(dst, vmap, face[0], origin, scale);
                    for (int i = 1; i < face.Count - 1; ++i) {
                        int v1 = get_dst_vert(dst, vmap, face[i], origin, scale);
                        int v2 = get_dst_vert(dst, vmap, face[i + 1], origin, scale);
                        // Two clipped faces that share >= 3 vertices can fan-triangulate across the same chord,
                        // hitting DMesh3.NonManifoldID; keep every triangle in the closed 2-cycle by falling back
                        // to fresh vertices (ExactMeshBoolean welds by exact position, #2355).
                        if (dst.AppendTriangle(v0, v1, v2) < 0)
                            append_raw_triangle(dst, dst.GetVertex(v0), dst.GetVertex(v1), dst.GetVertex(v2));
                        if (outTriKinds != null)
                            outTriKinds.Add(fk);
                    }
                }
                Vector3d vSum = Vector3d.Zero;
                int usedVerts = 0;
                for (int i = 0; i < vmap.Length; ++i) {
                    if (vmap[i] >= 0) {
                        vSum += dst.GetVertex(vmap[i]);
                        usedVerts++;
                    }
                }
                if (usedVerts < 4 || !is_strictly_positive_polyhedron(dst, firstTri, vSum / usedVerts))
                    nonPositivePolyhedron = true;
                return true;
            }

            int get_dst_vert(DMesh3 dst, int[] vmap, int idx, Vector3d origin, double scale)
            {
                if (vmap[idx] >= 0) return vmap[idx];
                int vid = dst.AppendVertex(scale == 1.0 && origin == Vector3d.Zero ? Verts[idx] : origin + scale * Verts[idx]);
                vmap[idx] = vid;
                return vid;
            }
        }

        static long dir_edge_key(int u, int v)
        {
            return ((long)u << 32) | (uint)v;
        }

        /// <summary>
        /// (#2214) Returns the bounding-box midpoint along <paramref name="axis"/> if and only if subtracting it
        /// from every vertex coordinate along that axis is IEEE-754 exact (Knuth TwoDiff residual == 0 with finite
        /// intermediates), else 0.0. Always returns the midpoint when Sterbenz's Lemma holds (e.g. UTM coordinates),
        /// preserves exact dyadic centerings, is strictly 2^k scale-equivariant, and guarantees |workVerts| &lt; 4.
        /// </summary>
        internal static double ExactOriginAxis(IReadOnlyList<Vector3d> verts, int axis, double min, double max)
        {
            double mid = 0.5 * min + 0.5 * max;
            if (!(Math.Abs(mid) >= MinNormalShift) || !MathUtil.IsFinite(mid))
                return 0.0;
            for (int i = 0; i < verts.Count; ++i) {
                double a = verts[i][axis];
                double s = a - mid;
                double bb = s - a;
                double err = (a - (s - bb)) + (-mid - bb);
                // Any overflow or NaN in s, bb, or err yields err = NaN or +/-Infinity, for which err != 0.0 is true.
                if (err != 0.0)
                    return 0.0;
            }
            return mid;
        }

        static bool unscale_mesh(DMesh3 mesh, Vector3d origin, int scaleExp)
        {
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d p = origin + scale_vec(mesh.GetVertex(vid), scaleExp);
                if (!p.IsFinite)
                    return false;
                mesh.SetVertex(vid, p);
            }
            return true;
        }

        static Vector3d scale_vec(Vector3d v, int exp)
        {
            return new Vector3d(
                ExactPoint3.ScaleB(v.x, exp),
                ExactPoint3.ScaleB(v.y, exp),
                ExactPoint3.ScaleB(v.z, exp));
        }

        static int pow2_exp(double v)
        {
            long bits = BitConverter.DoubleToInt64Bits(v);
            int biased = (int)((bits >> 52) & 0x7FFL);
            if (biased != 0)
                return biased - 1023;
            long sbits = BitConverter.DoubleToInt64Bits(v * 18014398509481984.0); // 2^54
            return (int)((sbits >> 52) & 0x7FFL) - 1023 - 54;
        }

        // ---- Seam-preserving coplanar cleanup (#2080 Option B) ----
        //
        // Removes redundant vertices inside flat offset faces and along straight creases between two flat faces
        // after the exact boolean, without modifying ExactMesh*. Boundary edges, non-manifold edges, and exact
        // touching-contact vertices (duplicated world positions, #1956) are locked. Every flat patch keeps a fixed
        // plane from its largest-area non-sliver triangle (merged small-to-large only when every vertex of the
        // smaller patch lies within planTol of the larger patch's plane), preventing cumulative drift on curved
        // surfaces. Ear clipping uses exact 2D Orient2d and intra-patch Lawson flips use exact InCircle in the
        // patch's dominant-axis projection. Every simplified candidate is verified closed, clean (when SafeRounding
        // is enabled), volume-consistent, and within the offset distance contract; localized self-intersections lock
        // the offending 1-rings and retry up to 2 times within the same work budget (#2345), and any remaining failure
        // rolls back cleanly to the unsimplified boolean result.
        bool try_simplify_coplanar_faces(ref DMesh3 res, DMesh3 workMesh, List<(Vector3d a, Vector3d b)> boundaryEdgeSegs,
            double dWork, double diagWork)
        {
            if (res == null || res.TriangleCount <= 4)
                return true;

            long budget = SimplifyWorkBudget > 0 ? SimplifyWorkBudget : Math.Max(65536L, 64L * res.TriangleCount);
            long totalWork = 0;
            HashSet<Vector3d> extraLocked = null;
            DMesh3 candidate = null;
            int removed = 0;
            bool preCheckedClean = false;
            bool preCheckedFailed = false;

            const int MaxSelfIntersectionRetries = 2;
            for (int attempt = 0; attempt <= MaxSelfIntersectionRetries; ++attempt) {
                long remBudget = budget - totalWork;
                if (remBudget <= 0) {
                    candidate = null;
                    removed = 0;
                    break;
                }
                candidate = CoplanarSimplifier.Run(res, dWork, diagWork, remBudget, Cancellation, out long workCount, out removed,
                    requireNonDegenerate: SafeRounding, extraLockedPositions: extraLocked);
                totalWork += workCount;
                SimplifyWorkCount = totalWork;

                if (is_cancelled()) {
                    fail(OffsetStatus.Cancelled, "cancelled during coplanar simplification");
                    return false;
                }
                if (candidate == null || removed == 0)
                    break;
                if (SimplifyAttemptHook != null) {
                    candidate = SimplifyAttemptHook(candidate, attempt);
                    if (candidate == null)
                        break;
                }

                if (!SafeRounding || SimplifyResultHook != null || attempt == MaxSelfIntersectionRetries || totalWork >= budget)
                    break;
                if (!ExactMeshBoolean.IsWindingClosed(candidate)) {
                    preCheckedFailed = true;
                    break;
                }

                string attemptReason = MeshRobustRepair.NotCleanReason(candidate, checkSelfIntersections: true);
                if (is_cancelled()) {
                    fail(OffsetStatus.Cancelled, "cancelled during coplanar simplification verification");
                    return false;
                }
                if (attemptReason == "" || is_pure_contacts_only(candidate, attemptReason)) {
                    preCheckedClean = true;
                    break;
                }
                if (attemptReason != "self-intersections") {
                    preCheckedFailed = true;
                    break;
                }

                // (#2345) A localized self-intersection (e.g. flattening across a nearby overhang) must not
                // discard valid simplification across the entire mesh: lock the offending triangles' vertices
                // (and their 1-ring neighborhoods in res) and retry within the same work budget.
                // Cap pair enumeration at SolidBooleanPipeline.FinalCheckPairCap so non-localized failures bail out
                // deterministically (SelfIntersectionPairsAtMost returns the complete sorted set when Count <= cap).
                var siPairs = MeshRepairMetrics.SelfIntersectionPairsAtMost(candidate, SolidBooleanPipeline.FinalCheckPairCap);
                if (is_cancelled()) {
                    fail(OffsetStatus.Cancelled, "cancelled during coplanar simplification verification");
                    return false;
                }
                if (siPairs.Count == 0 || siPairs.Count > SolidBooleanPipeline.FinalCheckPairCap) {
                    preCheckedFailed = true;
                    break;
                }
                if (extraLocked == null)
                    extraLocked = new HashSet<Vector3d>();
                int prevLocked = extraLocked.Count;
                for (int i = 0; i < siPairs.Count; ++i) {
                    Index3i fa = candidate.GetTriangle(siPairs[i].a);
                    Index3i fb = candidate.GetTriangle(siPairs[i].b);
                    extraLocked.Add(canon_pos(candidate.GetVertex(fa.a)));
                    extraLocked.Add(canon_pos(candidate.GetVertex(fa.b)));
                    extraLocked.Add(canon_pos(candidate.GetVertex(fa.c)));
                    extraLocked.Add(canon_pos(candidate.GetVertex(fb.a)));
                    extraLocked.Add(canon_pos(candidate.GetVertex(fb.b)));
                    extraLocked.Add(canon_pos(candidate.GetVertex(fb.c)));
                }
                if (extraLocked.Count == prevLocked) {
                    preCheckedFailed = true;
                    break;
                }
                SimplifySelfIntersectionRetries++;
            }

            if (candidate == null || removed == 0) {
                if (SimplifySelfIntersectionRetries > 0) {
                    SimplifyReverted = true;
                    SimplifyVerticesRemoved = 0;
                }
                return true;
            }

            if (SimplifyResultHook != null) {
                candidate = SimplifyResultHook(candidate);
                preCheckedClean = false;
                preCheckedFailed = false;
            }

            bool ok = !preCheckedFailed && candidate != null && candidate.TriangleCount > 0 && ExactMeshBoolean.IsWindingClosed(candidate);
            if (ok && SafeRounding && !preCheckedClean) {
                string reason = MeshRobustRepair.NotCleanReason(candidate, checkSelfIntersections: true);
                ok = reason == "" || is_pure_contacts_only(candidate, reason);
            }
            if (ok) {
                Vector2d vaBefore = MeshMeasurements.VolumeArea(res, res.TriangleIndices(), res.GetVertex);
                Vector2d vaAfter = MeshMeasurements.VolumeArea(candidate, candidate.TriangleIndices(), candidate.GetVertex);
                double areaBefore = Math.Max(0.0, vaBefore.y);
                double volRoundFloor = 64.0 * 1.1102230246251565e-16 * Math.Max(1.0, diagWork) * areaBefore;
                double volTol = Math.Max(1e-6 * dWork * areaBefore, Math.Max(1e-12 * Math.Abs(vaBefore.x), volRoundFloor));
                ok = MathUtil.IsFinite(vaAfter.x) && vaAfter.x > 0.0 && Math.Abs(vaAfter.x - vaBefore.x) <= volTol;
            }
            if (ok) {
                ok = verify_result_distances_core(candidate, workMesh, boundaryEdgeSegs, dWork, Mode, MiterLimit,
                    Cancellation, out OffsetStatus errStatus, out _);
                if (!ok && errStatus == OffsetStatus.Cancelled) {
                    fail(OffsetStatus.Cancelled, "cancelled during coplanar simplification verification");
                    return false;
                }
            }

            if (ok) {
                res = candidate;
                SimplifyVerticesRemoved = removed;
            } else {
                SimplifyReverted = true;
                SimplifyVerticesRemoved = 0;
            }
            return true;
        }

        internal sealed class CoplanarSimplifier
        {
            const int MaxVertexRechecks = 32;

            readonly Vector3d[] verts;
            readonly bool[] locked;
            readonly bool[] aliveVert;
            readonly List<Index3i> tris;
            readonly List<bool> aliveTri;
            readonly List<int> triPatch;
            readonly List<int>[] vertTris;
            readonly Dictionary<long, int> dirEdgeTri;
            readonly HashSet<long> lockedEdges;

            readonly List<Vector3d> patchNormal = new List<Vector3d>();
            readonly List<double> patchOffset = new List<double>();
            readonly List<double> patchArea2 = new List<double>();
            readonly List<int> patchProjAxis = new List<int>();
            readonly List<bool> patchProjFlip = new List<bool>();

            readonly double planTol;
            readonly double lineTol;
            readonly double sliverAltTol;
            readonly double minTriArea2;
            readonly long workBudget;
            readonly CancellationToken cancellation;

            long workCount;
            int removed;

            bool consume_work()
            {
                if (workCount >= workBudget)
                    return false;
                workCount++;
                return true;
            }

            CoplanarSimplifier(DMesh3 mesh, double dWork, double diagWork, long workBudget, CancellationToken cancellation,
                bool requireNonDegenerate, HashSet<Vector3d> extraLockedPositions = null)
            {
                this.workBudget = Math.Max(1L, workBudget);
                this.cancellation = cancellation;

                double refDiag = Math.Max(1.0, diagWork);
                // Keep planTol tight enough to preserve curved facets and the offset distance contract (<= 1e-6 * dWork,
                // <= 1e-8 * refDiag), while giving SafeRounding vertex nudges (~1e-9..1e-8 * refDiag) margin so 1-ulp
                // platform differences in input trig coordinates do not split flat offset faces.
                planTol = Math.Min(1e-6 * dWork, 1e-8 * refDiag);
                lineTol = Math.Min(1e-5 * dWork, Math.Max(4.0 * planTol, 1e-8 * refDiag));
                // Keep sliverAltTol tied to a tight rounding floor (not 2e5 * planTol) so real narrow bevel strips are
                // never misclassified as slivers, while micro-slivers whose normal can tilt past CoplanarDotThreshold
                // from rounding noise still bridge into adjacent patches.
                double baseRoundTol = Math.Min(1e-6 * dWork, Math.Max(1e-9 * dWork, 1e-11 * refDiag));
                sliverAltTol = 2e5 * baseRoundTol;
                if (requireNonDegenerate) {
                    double meshDiag = MeshRepairMetrics.TriangleBounds(mesh).DiagonalLength;
                    double dRef = (meshDiag > 0.0 && MathUtil.IsFinite(meshDiag)) ? meshDiag : diagWork;
                    minTriArea2 = 4e-12 * dRef * dRef;
                } else {
                    minTriArea2 = 0.0;
                }

                int nv = mesh.VertexCount;
                int nt = mesh.TriangleCount;
                verts = new Vector3d[nv];
                locked = new bool[nv];
                aliveVert = new bool[nv];
                vertTris = new List<int>[nv];
                var vidToLocal = new Dictionary<int, int>(nv);
                var posCount = new Dictionary<Vector3d, int>(nv);

                int vi = 0;
                foreach (int vid in mesh.VertexIndices()) {
                    Vector3d p = mesh.GetVertex(vid);
                    vidToLocal[vid] = vi;
                    verts[vi] = p;
                    aliveVert[vi] = true;
                    vertTris[vi] = new List<int>(6);
                    Vector3d cp = canon_pos(p);
                    posCount.TryGetValue(cp, out int c);
                    posCount[cp] = c + 1;
                    vi++;
                }
                for (int i = 0; i < nv; ++i) {
                    if (posCount[canon_pos(verts[i])] > 1)
                        locked[i] = true;
                }

                tris = new List<Index3i>(nt + nv);
                aliveTri = new List<bool>(nt + nv);
                triPatch = new List<int>(nt + nv);
                dirEdgeTri = new Dictionary<long, int>(nt * 3, PairKeys.Comparer);
                lockedEdges = new HashSet<long>(PairKeys.Comparer);
                var undirCount = new Dictionary<long, int>(nt * 2, PairKeys.Comparer);
                var badDirEdges = new HashSet<long>(PairKeys.Comparer);

                foreach (int tid in mesh.TriangleIndices()) {
                    Index3i f = mesh.GetTriangle(tid);
                    int a = vidToLocal[f.a], b = vidToLocal[f.b], c = vidToLocal[f.c];
                    int t = tris.Count;
                    tris.Add(new Index3i(a, b, c));
                    aliveTri.Add(true);
                    triPatch.Add(-1);
                    vertTris[a].Add(t);
                    vertTris[b].Add(t);
                    vertTris[c].Add(t);
                    record_initial_edge(a, b, t, undirCount, badDirEdges);
                    record_initial_edge(b, c, t, undirCount, badDirEdges);
                    record_initial_edge(c, a, t, undirCount, badDirEdges);
                }

                // Lock every boundary or non-manifold edge and all vertices of triangles touching them.
                int initialTris = tris.Count;
                for (int t = 0; t < initialTris; ++t) {
                    Index3i f = tris[t];
                    bool touchBad = is_bad_initial_edge(f.a, f.b, undirCount, badDirEdges)
                        || is_bad_initial_edge(f.b, f.c, undirCount, badDirEdges)
                        || is_bad_initial_edge(f.c, f.a, undirCount, badDirEdges);
                    if (touchBad)
                        lock_initial_tri(t);
                }

                // (#2345) On targeted lock-and-retry, lock every initial triangle touching a vertex that
                // participated in a self-intersection on the previous pass.
                if (extraLockedPositions != null && extraLockedPositions.Count > 0) {
                    for (int t = 0; t < initialTris; ++t) {
                        Index3i f = tris[t];
                        if (extraLockedPositions.Contains(canon_pos(verts[f.a]))
                            || extraLockedPositions.Contains(canon_pos(verts[f.b]))
                            || extraLockedPositions.Contains(canon_pos(verts[f.c])))
                            lock_initial_tri(t);
                    }
                }

                // Lock non-sliver triangles touching sharp foldback edges (dihedral > 120 deg, n0 . n1 < -0.5, e.g.
                // microscopic 180-degree pleats produced on rotated offsets) so ear clipping and Lawson flips never
                // modify a folded overhang and introduce self-intersections.
                // Micro-slivers (alt <= sliverAltTol) are excluded so Phase B can still flatten 1-ulp crease slivers
                // (e.g. rotated boxes simplifying to 12 triangles); any rare unlocked overhang that self-intersects is
                // caught and locked locally by the bounded lock-and-retry in try_simplify_coplanar_faces (#2345).
                var initNorm = new Vector3d[initialTris];
                var initValid = new bool[initialTris];
                for (int t = 0; t < initialTris; ++t) {
                    Index3i f = tris[t];
                    Vector3d a = verts[f.a], b = verts[f.b], c = verts[f.c];
                    Vector3d cr = (b - a).Cross(c - a);
                    double len = cr.Length;
                    double maxE = Math.Max((b - a).Length, Math.Max((c - b).Length, (a - c).Length));
                    double alt = maxE > 0.0 ? len / maxE : 0.0;
                    if (len > 0.0 && MathUtil.IsFinite(len) && alt > sliverAltTol) {
                        initNorm[t] = cr / len;
                        initValid[t] = true;
                    }
                }
                for (int t = 0; t < initialTris; ++t) {
                    if (!initValid[t]) continue;
                    Index3i f = tris[t];
                    for (int ek = 0; ek < 3; ++ek) {
                        int u = f[ek], v = f[(ek + 1) % 3];
                        if (!dirEdgeTri.TryGetValue(dir_edge_key(v, u), out int nb)) continue;
                        if (nb <= t || !initValid[nb]) continue;
                        if (initNorm[t].Dot(initNorm[nb]) < -0.5) {
                            lock_initial_tri(t);
                            lock_initial_tri(nb);
                        }
                    }
                }
            }

            void lock_initial_tri(int t)
            {
                Index3i f = tris[t];
                locked[f.a] = true;
                locked[f.b] = true;
                locked[f.c] = true;
                lockedEdges.Add(edge_key(f.a, f.b));
                lockedEdges.Add(edge_key(f.b, f.c));
                lockedEdges.Add(edge_key(f.c, f.a));
            }

            void record_initial_edge(int u, int v, int tri, Dictionary<long, int> undirCount, HashSet<long> badDirEdges)
            {
                long uk = edge_key(u, v);
                undirCount.TryGetValue(uk, out int c);
                undirCount[uk] = c + 1;
                long dk = dir_edge_key(u, v);
                if (dirEdgeTri.ContainsKey(dk))
                    badDirEdges.Add(uk);
                else
                    dirEdgeTri[dk] = tri;
            }

            bool is_bad_initial_edge(int u, int v, Dictionary<long, int> undirCount, HashSet<long> badDirEdges)
            {
                long uk = edge_key(u, v);
                if (badDirEdges.Contains(uk) || undirCount[uk] != 2)
                    return true;
                return !dirEdgeTri.ContainsKey(dir_edge_key(u, v)) || !dirEdgeTri.ContainsKey(dir_edge_key(v, u));
            }

            public static DMesh3 Run(DMesh3 mesh, double dWork, double diagWork, long workBudget,
                CancellationToken cancellation, out long workCount, out int removed, bool requireNonDegenerate = false,
                HashSet<Vector3d> extraLockedPositions = null)
            {
                var s = new CoplanarSimplifier(mesh, dWork, diagWork, workBudget, cancellation, requireNonDegenerate, extraLockedPositions);
                DMesh3 result = s.execute();
                workCount = s.workCount;
                removed = s.removed;
                return result;
            }

            DMesh3 execute()
            {
                if (cancellation.IsCancellationRequested)
                    return null;

                build_flat_patches();
                if (cancellation.IsCancellationRequested || workCount >= workBudget)
                    return null;

                int firstNewTri = tris.Count;
                remove_redundant_vertices();
                if (cancellation.IsCancellationRequested || removed == 0)
                    return null;

                if (workCount < workBudget)
                    lawson_flip_new_edges(firstNewTri);
                if (cancellation.IsCancellationRequested)
                    return null;

                return build_result_mesh();
            }

            void build_flat_patches()
            {
                int nt = tris.Count;
                var triNormal = new Vector3d[nt];
                var triArea2 = new double[nt];
                var isSliver = new bool[nt];
                var nonSliverOrder = new List<int>(nt);

                for (int t = 0; t < nt; ++t) {
                    Index3i f = tris[t];
                    Vector3d a = verts[f.a], b = verts[f.b], c = verts[f.c];
                    Vector3d cr = (b - a).Cross(c - a);
                    double area2 = cr.Length;
                    double maxE = Math.Max((b - a).Length, Math.Max((c - b).Length, (a - c).Length));
                    double alt = maxE > 0.0 ? area2 / maxE : 0.0;
                    triArea2[t] = area2;
                    if (area2 > 0.0 && MathUtil.IsFinite(area2) && alt > sliverAltTol) {
                        triNormal[t] = cr / area2;
                        nonSliverOrder.Add(t);
                    } else {
                        isSliver[t] = true;
                    }
                }

                // Deterministic seed order: largest non-sliver triangles first (highest plane precision), tie-break by index.
                nonSliverOrder.Sort((i, j) => {
                    int cmp = triArea2[j].CompareTo(triArea2[i]);
                    return cmp != 0 ? cmp : i.CompareTo(j);
                });

                var patchVerts = new List<List<int>>();
                var patchVertSets = new List<HashSet<int>>();
                var bfs = new Queue<int>();

                // Phase A: flood-fill connected non-sliver coplanar patches against each patch's fixed seed plane.
                for (int si = 0; si < nonSliverOrder.Count && workCount < workBudget; ++si) {
                    if ((si & 255) == 0 && cancellation.IsCancellationRequested)
                        return;
                    int seed = nonSliverOrder[si];
                    if (triPatch[seed] >= 0)
                        continue;

                    int pid = patchNormal.Count;
                    Vector3d n = triNormal[seed];
                    Index3i sf = tris[seed];
                    double c = (n.Dot(verts[sf.a]) + n.Dot(verts[sf.b]) + n.Dot(verts[sf.c])) / 3.0;
                    patchNormal.Add(n);
                    patchOffset.Add(c);
                    patchArea2.Add(0.0);
                    var pVerts = new List<int>(8);
                    var pSet = new HashSet<int>();
                    patchVerts.Add(pVerts);
                    patchVertSets.Add(pSet);

                    triPatch[seed] = pid;
                    bfs.Enqueue(seed);
                    double areaSum = 0.0;
                    while (bfs.Count > 0) {
                        if (!consume_work())
                            return;
                        int cur = bfs.Dequeue();
                        areaSum += triArea2[cur];
                        Index3i f = tris[cur];
                        add_patch_vert(f.a, pVerts, pSet);
                        add_patch_vert(f.b, pVerts, pSet);
                        add_patch_vert(f.c, pVerts, pSet);

                        try_flood_non_sliver(f.a, f.b, pid, n, c, isSliver, triNormal, bfs);
                        try_flood_non_sliver(f.b, f.c, pid, n, c, isSliver, triNormal, bfs);
                        try_flood_non_sliver(f.c, f.a, pid, n, c, isSliver, triNormal, bfs);
                    }
                    patchArea2[pid] = areaSum;
                }
                if (workCount >= workBudget)
                    return;

                // Phase B: assign sliver triangles adjacent to assigned patches via bounded BFS so 1-ulp sliver strips
                // do not split a flat face into disconnected patches.
                var sliverQueue = new Queue<int>();
                var inSliverQueue = new bool[nt];
                for (int t = 0; t < nt; ++t) {
                    if (!isSliver[t] || triPatch[t] >= 0) continue;
                    if (has_assigned_manifold_neighbor(t)) {
                        inSliverQueue[t] = true;
                        sliverQueue.Enqueue(t);
                    }
                }
                while (sliverQueue.Count > 0) {
                    if ((workCount & 255) == 0 && cancellation.IsCancellationRequested)
                        return;
                    int t = sliverQueue.Dequeue();
                    inSliverQueue[t] = false;
                    if (triPatch[t] >= 0)
                        continue;
                    if (!consume_work())
                        return;

                    Index3i f = tris[t];
                    Vector3d a = verts[f.a], b = verts[f.b], c = verts[f.c];
                    Vector3d cr = (b - a).Cross(c - a);

                    int bestPid = -1;
                    double bestProj = double.NegativeInfinity;
                    double bestArea = -1.0;
                    bool anyDistinctPlanes = false;
                    int firstCompatPid = -1;

                    for (int ek = 0; ek < 3; ++ek) {
                        int u = f[ek], v = f[(ek + 1) % 3];
                        if (lockedEdges.Contains(edge_key(u, v))) continue;
                        if (!dirEdgeTri.TryGetValue(dir_edge_key(v, u), out int nb)) continue;
                        int npid = triPatch[nb];
                        if (npid < 0) continue;
                        Vector3d pn = patchNormal[npid];
                        double pc = patchOffset[npid];
                        if (!(Math.Abs(pn.Dot(a) - pc) <= planTol)
                            || !(Math.Abs(pn.Dot(b) - pc) <= planTol)
                            || !(Math.Abs(pn.Dot(c) - pc) <= planTol))
                            continue;

                        if (firstCompatPid < 0)
                            firstCompatPid = npid;
                        else if (patchNormal[firstCompatPid].Dot(pn) <= CoplanarDotThreshold)
                            anyDistinctPlanes = true;

                        double proj = cr.Dot(pn);
                        double area = patchArea2[npid];
                        if (bestPid < 0
                            || proj > bestProj
                            || (proj == bestProj && (area > bestArea || (area == bestArea && npid < bestPid)))) {
                            bestPid = npid;
                            bestProj = proj;
                            bestArea = area;
                        }
                    }

                    // When multiple non-coplanar neighbor planes are compatible (sliver on a crease), require
                    // non-negative projected orientation so the sliver joins the face it lies on. When only one
                    // plane is compatible, also admit micro-pleat slivers (within planTol of that single plane,
                    // e.g. 1e-15-thick creases on rotated faces) so vertex removal can flatten them cleanly while
                    // ear-clipping and Lawson CCW guards prevent any folded output.
                    if (bestPid >= 0 && (!anyDistinctPlanes || bestProj >= 0.0)) {
                        triPatch[t] = bestPid;
                        var pv = patchVerts[bestPid];
                        var ps = patchVertSets[bestPid];
                        add_patch_vert(f.a, pv, ps);
                        add_patch_vert(f.b, pv, ps);
                        add_patch_vert(f.c, pv, ps);
                        for (int ek = 0; ek < 3; ++ek) {
                            int u = f[ek], v = f[(ek + 1) % 3];
                            if (lockedEdges.Contains(edge_key(u, v))) continue;
                            if (!dirEdgeTri.TryGetValue(dir_edge_key(v, u), out int nb)) continue;
                            if (isSliver[nb] && triPatch[nb] < 0 && !inSliverQueue[nb]) {
                                inSliverQueue[nb] = true;
                                sliverQueue.Enqueue(nb);
                            }
                        }
                    }
                }
                if (workCount >= workBudget)
                    return;

                // Phase C: small-to-large merging of adjacent coplanar patches (including patches bridged by slivers),
                // verifying every vertex against the larger-area patch's fixed plane (zero drift) and merging vertex
                // sets small-to-large (O(V log V)) with generation-keyed rejected-pair caching.
                int np = patchNormal.Count;
                var parent = new int[np];
                var patchPlaneGen = new int[np];
                for (int p = 0; p < np; ++p) parent[p] = p;
                var rejectedPairs = new HashSet<(int rLo, int rHi, int gLo, int gHi)>();

                for (int t = 0; t < nt && workCount < workBudget; ++t) {
                    if ((t & 255) == 0 && cancellation.IsCancellationRequested)
                        return;
                    int pA = triPatch[t];
                    if (pA < 0) continue;
                    Index3i f = tris[t];
                    for (int ek = 0; ek < 3 && workCount < workBudget; ++ek) {
                        int u = f[ek], v = f[(ek + 1) % 3];
                        if (lockedEdges.Contains(edge_key(u, v))) continue;
                        if (!dirEdgeTri.TryGetValue(dir_edge_key(v, u), out int nb)) continue;
                        if (nb <= t) continue;
                        int pB = triPatch[nb];
                        if (pB < 0) continue;
                        int rA = dsu_find(parent, pA);
                        int rB = dsu_find(parent, pB);
                        if (rA == rB) continue;

                        int rLo = rA < rB ? rA : rB;
                        int rHi = rA < rB ? rB : rA;
                        var pairKey = (rLo, rHi, patchPlaneGen[rLo], patchPlaneGen[rHi]);
                        if (rejectedPairs.Contains(pairKey))
                            continue;

                        int planeSrc = (patchArea2[rA] > patchArea2[rB] || (patchArea2[rA] == patchArea2[rB] && rA < rB)) ? rA : rB;
                        int other = planeSrc == rA ? rB : rA;
                        if (patchNormal[planeSrc].Dot(patchNormal[other]) <= CoplanarDotThreshold) {
                            rejectedPairs.Add(pairKey);
                            continue;
                        }

                        Vector3d keepN = patchNormal[planeSrc];
                        double keepC = patchOffset[planeSrc];
                        var otherVerts = patchVerts[other];
                        bool allFit = true;
                        for (int k = 0; k < otherVerts.Count; ++k) {
                            if (!consume_work())
                                return;
                            if (!(Math.Abs(keepN.Dot(verts[otherVerts[k]]) - keepC) <= planTol)) {
                                allFit = false;
                                break;
                            }
                        }
                        if (!allFit) {
                            rejectedPairs.Add(pairKey);
                            continue;
                        }

                        // Merge the smaller vertex set into the larger vertex set (O(V log V) total) while keeping
                        // planeSrc's fixed plane parameters on the surviving root.
                        int dstRoot = patchVerts[rA].Count >= patchVerts[rB].Count ? rA : rB;
                        int srcRoot = dstRoot == rA ? rB : rA;
                        parent[srcRoot] = dstRoot;
                        patchPlaneGen[dstRoot]++;
                        patchNormal[dstRoot] = keepN;
                        patchOffset[dstRoot] = keepC;
                        patchArea2[dstRoot] = patchArea2[rA] + patchArea2[rB];
                        var dstVerts = patchVerts[dstRoot];
                        var dstSet = patchVertSets[dstRoot];
                        var srcVerts = patchVerts[srcRoot];
                        for (int k = 0; k < srcVerts.Count; ++k) {
                            if (!consume_work())
                                return;
                            add_patch_vert(srcVerts[k], dstVerts, dstSet);
                        }
                        patchVerts[srcRoot] = null;
                        patchVertSets[srcRoot] = null;
                    }
                }
                if (workCount >= workBudget)
                    return;

                for (int t = 0; t < nt; ++t) {
                    if (triPatch[t] >= 0)
                        triPatch[t] = dsu_find(parent, triPatch[t]);
                }

                for (int p = 0; p < np; ++p) {
                    Vector3d n = patchNormal[p];
                    double ax = Math.Abs(n.x), ay = Math.Abs(n.y), az = Math.Abs(n.z);
                    if (ax >= ay && ax >= az) {
                        patchProjAxis.Add(0);
                        patchProjFlip.Add(n.x < 0.0);
                    } else if (ay >= az) {
                        patchProjAxis.Add(1);
                        patchProjFlip.Add(n.y < 0.0);
                    } else {
                        patchProjAxis.Add(2);
                        patchProjFlip.Add(n.z < 0.0);
                    }
                }
            }

            static void add_patch_vert(int v, List<int> list, HashSet<int> set)
            {
                if (set.Add(v))
                    list.Add(v);
            }

            void try_flood_non_sliver(int u, int v, int pid, Vector3d n, double c,
                bool[] isSliver, Vector3d[] triNormal, Queue<int> bfs)
            {
                if (lockedEdges.Contains(edge_key(u, v)))
                    return;
                if (!dirEdgeTri.TryGetValue(dir_edge_key(v, u), out int nb))
                    return;
                if (isSliver[nb] || triPatch[nb] >= 0)
                    return;
                if (triNormal[nb].Dot(n) <= CoplanarDotThreshold)
                    return;
                Index3i f = tris[nb];
                if (!(Math.Abs(n.Dot(verts[f.a]) - c) <= planTol)
                    || !(Math.Abs(n.Dot(verts[f.b]) - c) <= planTol)
                    || !(Math.Abs(n.Dot(verts[f.c]) - c) <= planTol))
                    return;
                triPatch[nb] = pid;
                bfs.Enqueue(nb);
            }

            bool has_assigned_manifold_neighbor(int t)
            {
                Index3i f = tris[t];
                for (int ek = 0; ek < 3; ++ek) {
                    int u = f[ek], v = f[(ek + 1) % 3];
                    if (lockedEdges.Contains(edge_key(u, v))) continue;
                    if (dirEdgeTri.TryGetValue(dir_edge_key(v, u), out int nb) && triPatch[nb] >= 0)
                        return true;
                }
                return false;
            }

            void remove_redundant_vertices()
            {
                int nv = verts.Length;
                var candidates = new List<int>(nv);
                for (int v = 0; v < nv; ++v) {
                    if (!locked[v] && vertTris[v].Count >= 3)
                        candidates.Add(v);
                }
                candidates.Sort((a, b) => {
                    Vector3d pa = verts[a], pb = verts[b];
                    int c = pa.x.CompareTo(pb.x);
                    if (c != 0) return c;
                    c = pa.y.CompareTo(pb.y);
                    if (c != 0) return c;
                    c = pa.z.CompareTo(pb.z);
                    return c != 0 ? c : a.CompareTo(b);
                });

                var queue = new Queue<int>(candidates.Count);
                var inQueue = new bool[nv];
                var rechecks = new int[nv];
                for (int i = 0; i < candidates.Count; ++i) {
                    int v = candidates[i];
                    inQueue[v] = true;
                    queue.Enqueue(v);
                }

                var fanTris = new List<int>(16);
                var rimVerts = new List<int>(16);
                var newTris0 = new List<Index3i>(16);
                var newTris1 = new List<Index3i>(16);
                var rimStamp = new int[nv];
                int curRimStamp = 0;
                int pops = 0;

                while (queue.Count > 0 && workCount < workBudget) {
                    if ((++pops & 255) == 0 && cancellation.IsCancellationRequested)
                        return;
                    int v = queue.Dequeue();
                    inQueue[v] = false;
                    if (!aliveVert[v] || locked[v] || vertTris[v].Count < 3)
                        continue;

                    if (try_remove_vertex(v, fanTris, rimVerts, newTris0, newTris1, rimStamp, ref curRimStamp)) {
                        aliveVert[v] = false;
                        removed++;
                        for (int i = 0; i < rimVerts.Count; ++i) {
                            int r = rimVerts[i];
                            if (aliveVert[r] && !locked[r] && !inQueue[r] && rechecks[r] < MaxVertexRechecks) {
                                rechecks[r]++;
                                inQueue[r] = true;
                                queue.Enqueue(r);
                            }
                        }
                    }
                }
            }

            bool try_remove_vertex(int v, List<int> fanTris, List<int> rimVerts,
                List<Index3i> newTris0, List<Index3i> newTris1, int[] rimStamp, ref int curRimStamp)
            {
                var inc = vertTris[v];
                int deg = inc.Count;
                if (deg < 3)
                    return false;

                // Pick deterministic starting triangle (smallest index in inc).
                int startTri = inc[0];
                for (int i = 1; i < deg; ++i) {
                    if (inc[i] < startTri) startTri = inc[i];
                }

                fanTris.Clear();
                rimVerts.Clear();
                curRimStamp++;

                int curTri = startTri;
                for (int step = 0; step < deg; ++step) {
                    if (!consume_work())
                        return false;
                    if (!aliveTri[curTri] || triPatch[curTri] < 0)
                        return false;
                    if (!tri_opposite_edge(tris[curTri], v, out int rCur, out int rNext))
                        return false;
                    if (lockedEdges.Contains(edge_key(v, rCur))
                        || lockedEdges.Contains(edge_key(v, rNext))
                        || lockedEdges.Contains(edge_key(rCur, rNext)))
                        return false;
                    if (rimStamp[rCur] == curRimStamp)
                        return false;
                    rimStamp[rCur] = curRimStamp;
                    fanTris.Add(curTri);
                    rimVerts.Add(rCur);

                    // Next CCW triangle around v shares twin spoke (v -> rNext) opposite curTri's (rNext -> v).
                    if (!dirEdgeTri.TryGetValue(dir_edge_key(v, rNext), out int nextTri))
                        return false;
                    curTri = nextTri;
                }
                if (curTri != startTri || fanTris.Count != deg)
                    return false;

                // Count patch transitions around the cyclic fan.
                int trans0 = -1, trans1 = -1, transCount = 0;
                int prevP = triPatch[fanTris[deg - 1]];
                for (int j = 0; j < deg; ++j) {
                    int curP = triPatch[fanTris[j]];
                    if (curP != prevP) {
                        if (transCount == 0) trans0 = j;
                        else if (transCount == 1) trans1 = j;
                        transCount++;
                        if (transCount > 2)
                            return false;
                    }
                    prevP = curP;
                }

                if (transCount == 0) {
                    // Interior vertex of a single flat patch.
                    if (deg == 3) {
                        // Guard against collapsing a 4-triangle sliver shell into opposite-winding duplicate faces.
                        int r0 = rimVerts[0], r1 = rimVerts[1], r2 = rimVerts[2];
                        if (dirEdgeTri.TryGetValue(dir_edge_key(r1, r0), out int tOut)
                            && aliveTri[tOut]
                            && third_vert(tris[tOut], r1, r0) == r2)
                            return false;
                    }
                    int pid = triPatch[fanTris[0]];
                    newTris0.Clear();
                    if (!try_ear_clip(rimVerts, pid, newTris0))
                        return false;
                    commit_removal(v, fanTris, newTris0, pid, null, -1);
                    return true;
                }

                if (transCount == 2) {
                    // Vertex on a straight crease between two flat patches p0 and p1.
                    int p0 = triPatch[fanTris[trans0]];
                    int p1 = triPatch[fanTris[trans1]];
                    int rA = rimVerts[trans0];
                    int rB = rimVerts[trans1];

                    // Verify v lies strictly on segment (rA, rB) within lineTol.
                    Vector3d pA = verts[rA], pB = verts[rB], pV = verts[v];
                    Vector3d ab = pB - pA;
                    double abLen = ab.Length;
                    if (!(abLen > 4.0 * lineTol))
                        return false;
                    Vector3d dir = ab / abLen;
                    double proj = (pV - pA).Dot(dir);
                    if (!(proj > 0.0 && proj < abLen))
                        return false;
                    Vector3d perp = (pV - pA) - proj * dir;
                    if (!(perp.Length <= lineTol))
                        return false;

                    var arc0 = extract_arc(rimVerts, trans0, trans1);
                    var arc1 = extract_arc(rimVerts, trans1, trans0);
                    if (arc0.Count < 2 || arc1.Count < 2 || (arc0.Count < 3 && arc1.Count < 3))
                        return false;

                    // Validate chord edge (rA, rB) availability and no opposite-winding duplicate collapse.
                    bool chordExists = edge_exists(rA, rB);
                    int outsideOppForSliver0 = -1;
                    int outsideOppForSliver1 = -1;
                    if (arc0.Count >= 3 && arc1.Count >= 3) {
                        if (chordExists)
                            return false;
                    } else if (arc0.Count == 2) {
                        // Arc 0 is the single sliver triangle (v, rA, rB) whose rim edge (rA -> rB) is deleted;
                        // Arc 1's closing half-edge (rA -> rB) will pair with outside twin (rB -> rA).
                        if (!dirEdgeTri.TryGetValue(dir_edge_key(rB, rA), out int tOut) || !aliveTri[tOut])
                            return false;
                        outsideOppForSliver0 = third_vert(tris[tOut], rB, rA);
                        if (outsideOppForSliver0 < 0)
                            return false;
                    } else {
                        // Arc 1 is the single sliver triangle (v, rB, rA) whose rim edge (rB -> rA) is deleted;
                        // Arc 0's closing half-edge (rB -> rA) will pair with outside twin (rA -> rB).
                        if (!dirEdgeTri.TryGetValue(dir_edge_key(rA, rB), out int tOut) || !aliveTri[tOut])
                            return false;
                        outsideOppForSliver1 = third_vert(tris[tOut], rA, rB);
                        if (outsideOppForSliver1 < 0)
                            return false;
                    }

                    newTris0.Clear();
                    newTris1.Clear();
                    if (arc0.Count >= 3) {
                        if (!try_ear_clip(arc0, p0, newTris0))
                            return false;
                        if (outsideOppForSliver1 >= 0 && contains_closing_tri_with_third(newTris0, rB, rA, outsideOppForSliver1))
                            return false;
                    }
                    if (arc1.Count >= 3) {
                        if (!try_ear_clip(arc1, p1, newTris1))
                            return false;
                        if (outsideOppForSliver0 >= 0 && contains_closing_tri_with_third(newTris1, rA, rB, outsideOppForSliver0))
                            return false;
                    }

                    commit_removal(v, fanTris, newTris0, p0, newTris1, p1);
                    return true;
                }

                return false;
            }

            static List<int> extract_arc(List<int> rim, int startIdx, int endIdx)
            {
                int n = rim.Count;
                var arc = new List<int>(n);
                int idx = startIdx;
                while (true) {
                    arc.Add(rim[idx]);
                    if (idx == endIdx) break;
                    idx = (idx + 1) % n;
                }
                return arc;
            }

            static bool contains_closing_tri_with_third(List<Index3i> trisList, int u, int v, int forbiddenThird)
            {
                for (int i = 0; i < trisList.Count; ++i) {
                    int w = third_vert(trisList[i], u, v);
                    if (w == forbiddenThird)
                        return true;
                }
                return false;
            }

            static int third_vert(Index3i f, int u, int v)
            {
                if (f.a == u && f.b == v) return f.c;
                if (f.b == u && f.c == v) return f.a;
                if (f.c == u && f.a == v) return f.b;
                return -1;
            }

            static bool tri_opposite_edge(Index3i f, int v, out int rCur, out int rNext)
            {
                if (f.a == v) { rCur = f.b; rNext = f.c; return true; }
                if (f.b == v) { rCur = f.c; rNext = f.a; return true; }
                if (f.c == v) { rCur = f.a; rNext = f.b; return true; }
                rCur = rNext = -1;
                return false;
            }

            Vector2d project_2d(int vid, int axis, bool flip)
            {
                Vector3d p = verts[vid];
                double u, w;
                if (axis == 0) { u = p.y; w = p.z; }
                else if (axis == 1) { u = p.z; w = p.x; }
                else { u = p.x; w = p.y; }
                return flip ? new Vector2d(w, u) : new Vector2d(u, w);
            }

            bool edge_exists(int u, int v)
            {
                return dirEdgeTri.ContainsKey(dir_edge_key(u, v)) || dirEdgeTri.ContainsKey(dir_edge_key(v, u));
            }

            internal static bool IsSimple2DPolygonForTest(List<Vector2d> p2)
            {
                long w = 0;
                return is_simple_2d_polygon_core(p2, ref w, long.MaxValue);
            }

            bool is_simple_2d_polygon(List<Vector2d> p2)
            {
                return is_simple_2d_polygon_core(p2, ref workCount, workBudget);
            }

            static bool is_simple_2d_polygon_core(List<Vector2d> p2, ref long workCount, long workBudget)
            {
                int m = p2.Count;
                for (int i = 0; i < m; ++i) {
                    Vector2d a = p2[i];
                    Vector2d b = p2[(i + 1) % m];
                    if (a.x == b.x && a.y == b.y)
                        return false;
                    // Reject 180-degree hairpins at adjacent collinear edges via exact multiplication-free sign comparison.
                    Vector2d prev = p2[(i + m - 1) % m];
                    if (ExactPredicates.Orient2d(prev, a, b) == 0
                        && ((prev.x > a.x && b.x > a.x) || (prev.x < a.x && b.x < a.x)
                            || (prev.y > a.y && b.y > a.y) || (prev.y < a.y && b.y < a.y)))
                        return false;
                }
                for (int i = 0; i < m; ++i) {
                    Vector2d a = p2[i];
                    Vector2d b = p2[(i + 1) % m];
                    double minAx = a.x < b.x ? a.x : b.x, maxAx = a.x > b.x ? a.x : b.x;
                    double minAy = a.y < b.y ? a.y : b.y, maxAy = a.y > b.y ? a.y : b.y;
                    for (int j = i + 2; j < m; ++j) {
                        if (i == 0 && j == m - 1)
                            continue;
                        if (workCount >= workBudget)
                            return false;
                        workCount++;
                        Vector2d c = p2[j];
                        Vector2d d = p2[(j + 1) % m];
                        if (maxAx < (c.x < d.x ? c.x : d.x) || (c.x > d.x ? c.x : d.x) < minAx
                            || maxAy < (c.y < d.y ? c.y : d.y) || (c.y > d.y ? c.y : d.y) < minAy)
                            continue;
                        int o1 = ExactPredicates.Orient2d(a, b, c);
                        int o2 = ExactPredicates.Orient2d(a, b, d);
                        int o3 = ExactPredicates.Orient2d(c, d, a);
                        int o4 = ExactPredicates.Orient2d(c, d, b);
                        if (o1 != o2 && o3 != o4)
                            return false;
                        if (o1 == 0 && o2 == 0)
                            return false;
                    }
                }
                return true;
            }

            bool try_ear_clip(List<int> poly, int pid, List<Index3i> outTris)
            {
                int m = poly.Count;
                if (m < 3)
                    return false;

                int axis = patchProjAxis[pid];
                bool flip = patchProjFlip[pid];
                Vector3d patchN = patchNormal[pid];

                var ring = new List<int>(m);
                var p2 = new List<Vector2d>(m);
                for (int i = 0; i < m; ++i) {
                    ring.Add(poly[i]);
                    p2.Add(project_2d(poly[i], axis, flip));
                }

                // Polygon must be strictly simple and positively oriented (exact CCW at its lexicographically smallest vertex).
                if (m > 3 && !is_simple_2d_polygon(p2))
                    return false;
                int minIdx = 0;
                Vector2d minP = p2[0];
                for (int i = 1; i < m; ++i) {
                    Vector2d q = p2[i];
                    if (q.x < minP.x || (q.x == minP.x && q.y < minP.y)) {
                        minIdx = i;
                        minP = q;
                    }
                }
                if (ExactPredicates.Orient2d(p2[(minIdx + m - 1) % m], minP, p2[(minIdx + 1) % m]) <= 0)
                    return false;

                var addedDiags = new HashSet<long>(PairKeys.Comparer);
                int cursor = 0;

                // Clip the first valid ear from a rolling cursor (O(n^2) on convex caps, O(n^3) worst-case,
                // metered by workBudget; subsequent Lawson flips optimize interior edges to exact Delaunay).
                while (ring.Count > 3) {
                    int n = ring.Count;
                    int chosenIdx = -1;

                    for (int offset = 0; offset < n; ++offset) {
                        if (!consume_work())
                            return false;

                        int i = (cursor + offset) % n;
                        int prevIdx = (i + n - 1) % n;
                        int nextIdx = (i + 1) % n;
                        int vPrev = ring[prevIdx], vCurr = ring[i], vNext = ring[nextIdx];
                        if (vPrev == vNext)
                            continue;

                        Vector2d a2 = p2[prevIdx], b2 = p2[i], c2 = p2[nextIdx];
                        if (ExactPredicates.Orient2d(a2, b2, c2) <= 0)
                            continue;

                        long diagKey = edge_key(vPrev, vNext);
                        if (edge_exists(vPrev, vNext) || addedDiags.Contains(diagKey))
                            continue;

                        Vector3d a3 = verts[vPrev], b3 = verts[vCurr], c3 = verts[vNext];
                        if (!(((b3 - a3).Cross(c3 - a3)).Dot(patchN) > minTriArea2))
                            continue;

                        bool blocked = false;
                        for (int j = 0; j < n; ++j) {
                            if (j == prevIdx || j == i || j == nextIdx)
                                continue;
                            if (!consume_work())
                                return false;
                            Vector2d q2 = p2[j];
                            if (ExactPredicates.Orient2d(a2, b2, q2) >= 0
                                && ExactPredicates.Orient2d(b2, c2, q2) >= 0
                                && ExactPredicates.Orient2d(c2, a2, q2) >= 0) {
                                blocked = true;
                                break;
                            }
                        }
                        if (blocked)
                            continue;

                        chosenIdx = i;
                        break;
                    }

                    if (chosenIdx < 0)
                        return false;

                    int bp = (chosenIdx + n - 1) % n;
                    int bn = (chosenIdx + 1) % n;
                    outTris.Add(new Index3i(ring[bp], ring[chosenIdx], ring[bn]));
                    addedDiags.Add(edge_key(ring[bp], ring[bn]));
                    ring.RemoveAt(chosenIdx);
                    p2.RemoveAt(chosenIdx);
                    cursor = chosenIdx % ring.Count;
                }

                // Final triangle.
                if (ExactPredicates.Orient2d(p2[0], p2[1], p2[2]) <= 0)
                    return false;
                Vector3d f0 = verts[ring[0]], f1 = verts[ring[1]], f2 = verts[ring[2]];
                if (!(((f1 - f0).Cross(f2 - f0)).Dot(patchN) > minTriArea2))
                    return false;
                outTris.Add(new Index3i(ring[0], ring[1], ring[2]));
                return true;
            }

            void commit_removal(int v, List<int> fanTris, List<Index3i> newTris0, int p0, List<Index3i> newTris1, int p1)
            {
                for (int i = 0; i < fanTris.Count; ++i)
                    remove_tri(fanTris[i]);
                vertTris[v].Clear();

                if (newTris0 != null) {
                    for (int i = 0; i < newTris0.Count; ++i)
                        add_tri(newTris0[i], p0);
                }
                if (newTris1 != null) {
                    for (int i = 0; i < newTris1.Count; ++i)
                        add_tri(newTris1[i], p1);
                }
            }

            void remove_tri(int t)
            {
                Index3i f = tris[t];
                aliveTri[t] = false;
                dirEdgeTri.Remove(dir_edge_key(f.a, f.b));
                dirEdgeTri.Remove(dir_edge_key(f.b, f.c));
                dirEdgeTri.Remove(dir_edge_key(f.c, f.a));
                swap_remove(vertTris[f.a], t);
                swap_remove(vertTris[f.b], t);
                swap_remove(vertTris[f.c], t);
            }

            static void swap_remove(List<int> list, int value)
            {
                int last = list.Count - 1;
                for (int i = 0; i <= last; ++i) {
                    if (list[i] == value) {
                        if (i != last) list[i] = list[last];
                        list.RemoveAt(last);
                        return;
                    }
                }
            }

            void add_tri(Index3i f, int pid)
            {
                int t = tris.Count;
                tris.Add(f);
                aliveTri.Add(true);
                triPatch.Add(pid);
                dirEdgeTri[dir_edge_key(f.a, f.b)] = t;
                dirEdgeTri[dir_edge_key(f.b, f.c)] = t;
                dirEdgeTri[dir_edge_key(f.c, f.a)] = t;
                vertTris[f.a].Add(t);
                vertTris[f.b].Add(t);
                vertTris[f.c].Add(t);
            }

            void remove_tri_edges_only(int t)
            {
                Index3i f = tris[t];
                aliveTri[t] = false;
                dirEdgeTri.Remove(dir_edge_key(f.a, f.b));
                dirEdgeTri.Remove(dir_edge_key(f.b, f.c));
                dirEdgeTri.Remove(dir_edge_key(f.c, f.a));
            }

            void add_tri_edges_only(Index3i f, int pid)
            {
                int t = tris.Count;
                tris.Add(f);
                aliveTri.Add(true);
                triPatch.Add(pid);
                dirEdgeTri[dir_edge_key(f.a, f.b)] = t;
                dirEdgeTri[dir_edge_key(f.b, f.c)] = t;
                dirEdgeTri[dir_edge_key(f.c, f.a)] = t;
            }

            void lawson_flip_new_edges(int firstNewTri)
            {
                var flipQueue = new Queue<(int a, int b)>();
                var queued = new HashSet<long>(PairKeys.Comparer);
                for (int t = firstNewTri; t < tris.Count; ++t) {
                    if (!aliveTri[t]) continue;
                    Index3i f = tris[t];
                    enqueue_flip_edge(f.a, f.b, flipQueue, queued);
                    enqueue_flip_edge(f.b, f.c, flipQueue, queued);
                    enqueue_flip_edge(f.c, f.a, flipQueue, queued);
                }

                int iter = 0;
                while (flipQueue.Count > 0) {
                    if ((++iter & 255) == 0 && cancellation.IsCancellationRequested)
                        return;
                    if (!consume_work())
                        return;
                    var (a, b) = flipQueue.Dequeue();
                    queued.Remove(edge_key(a, b));

                    if (!dirEdgeTri.TryGetValue(dir_edge_key(a, b), out int t0) || !aliveTri[t0])
                        continue;
                    if (!dirEdgeTri.TryGetValue(dir_edge_key(b, a), out int t1) || !aliveTri[t1])
                        continue;
                    int pid = triPatch[t0];
                    if (pid < 0 || triPatch[t1] != pid)
                        continue;

                    int c = third_vert(tris[t0], a, b);
                    int d = third_vert(tris[t1], b, a);
                    if (c < 0 || d < 0 || c == d || edge_exists(c, d))
                        continue;

                    int axis = patchProjAxis[pid];
                    bool flip = patchProjFlip[pid];
                    Vector2d pA = project_2d(a, axis, flip);
                    Vector2d pB = project_2d(b, axis, flip);
                    Vector2d pC = project_2d(c, axis, flip);
                    Vector2d pD = project_2d(d, axis, flip);

                    // Both input triangles must be strictly CCW in the patch projection (required by InCircle and
                    // to prevent flipping folded slivers into self-intersections), as well as both output triangles.
                    if (ExactPredicates.Orient2d(pA, pB, pC) <= 0 || ExactPredicates.Orient2d(pB, pA, pD) <= 0)
                        continue;
                    if (ExactPredicates.Orient2d(pA, pD, pC) <= 0 || ExactPredicates.Orient2d(pB, pC, pD) <= 0)
                        continue;
                    if (ExactPredicates.InCircle(pA, pB, pC, pD) <= 0)
                        continue;

                    Vector3d patchN = patchNormal[pid];
                    if (!(((verts[d] - verts[a]).Cross(verts[c] - verts[a])).Dot(patchN) > minTriArea2)
                        || !(((verts[c] - verts[b]).Cross(verts[d] - verts[b])).Dot(patchN) > minTriArea2))
                        continue;

                    var nf0 = new Index3i(a, d, c);
                    var nf1 = new Index3i(b, c, d);

                    remove_tri_edges_only(t0);
                    remove_tri_edges_only(t1);
                    add_tri_edges_only(nf0, pid);
                    add_tri_edges_only(nf1, pid);

                    enqueue_flip_edge(a, d, flipQueue, queued);
                    enqueue_flip_edge(d, b, flipQueue, queued);
                    enqueue_flip_edge(b, c, flipQueue, queued);
                    enqueue_flip_edge(c, a, flipQueue, queued);
                }
            }

            void enqueue_flip_edge(int a, int b, Queue<(int a, int b)> flipQueue, HashSet<long> queued)
            {
                if (locked[a] && locked[b])
                    return;
                long uk = edge_key(a, b);
                if (lockedEdges.Contains(uk) || !queued.Add(uk))
                    return;
                flipQueue.Enqueue((a, b));
            }

            DMesh3 build_result_mesh()
            {
                int nv = verts.Length;
                var remap = new int[nv];
                for (int i = 0; i < nv; ++i) remap[i] = -1;

                var dst = new DMesh3();
                for (int t = 0; t < tris.Count; ++t) {
                    if (!aliveTri[t]) continue;
                    Index3i f = tris[t];
                    int a = map_out_vert(dst, remap, f.a);
                    int b = map_out_vert(dst, remap, f.b);
                    int c = map_out_vert(dst, remap, f.c);
                    if (dst.AppendTriangle(a, b, c) < 0)
                        return null;
                }
                return dst;
            }

            int map_out_vert(DMesh3 dst, int[] remap, int v)
            {
                int id = remap[v];
                if (id >= 0) return id;
                id = dst.AppendVertex(verts[v]);
                remap[v] = id;
                return id;
            }
        }
    }
}
