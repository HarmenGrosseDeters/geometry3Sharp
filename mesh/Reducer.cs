using System;
using System.Collections.Generic;
using System.Diagnostics;


namespace g3
{

    /// <summary>
    /// Mesh Simplication - implementation of Garland &amp; Heckbert Quadric Error Metric (QEM) Simplification.
    ///
    /// Collapses edges in place, cheapest quadric error first, until a target is reached:
    /// ReduceToTriangleCount(), ReduceToVertexCount(), ReduceToEdgeLength() or ReduceToMaxQuadricError().
    /// The mesh passed to the constructor is modified; vertex and triangle ids are not compacted.
    /// There is no return value: a target can be missed when no allowed collapse is left (collapses that
    /// would flip a normal, break the link condition, violate constraints, move boundary vertices, exceed
    /// MaxDeviation or create self-intersections are skipped), so check mesh.TriangleCount afterwards.
    ///
    /// Boundaries: with PreserveBoundaryShape (default) boundary vertices are never moved (a collapse keeps the
    /// boundary vertex), so the boundary only loses vertices. For a guaranteed geometric tolerance set
    /// MaxDeviation (certified one-sided bound to the input surface; MaxDeviationTwoSided adds the other direction). Use <see cref="MeshConstraints"/> via
    /// SetExternalConstraints() to fix vertices or edges.
    ///
    /// Prefer Reducer to lower the triangle count while keeping the shape. Use <see cref="Remesher"/> instead
    /// for uniform, well-shaped triangles of a given edge length (Reducer keeps long thin triangles in flat
    /// regions).
    ///
    /// Supported input range (docs/internal/QA.md 2.5a): every nonzero coordinate has a magnitude in [2^-200, 2^200]. Measured (sphere, reduction to a quarter of the
    /// triangles): works from 2^-250 to 2^500; below 2^-300 it reduces nothing, above 2^700 the mesh turns invalid.
    /// </summary>
	public partial class Reducer : MeshRefinerBase
	{
        protected IProjectionTarget target = null;

		// other options

		/// <summary>
		/// if true (default), we try to find position for collapsed vertices that
		/// minimizes quadric error. If false we just use midpoints.
		/// Note: using midpoints is *significantly* slower, because it results
		/// in may more points that would cause a triangle flip, which are then rejected.
		/// (Also results in more invalid collapses, not sure why though...)
		/// </summary>
		public bool MinimizeQuadricPositionError = true;

        /// <summary>
        /// Weight each triangle's plane quadric by its area (default). If false, every plane counts once,
        /// so errors are sums of squared distances to the original planes; small triangles at sharp
        /// corners then keep their full influence (useful with ReduceToMaxQuadricError).
        /// </summary>
        public bool AreaWeightedQuadrics = true;

        /// <summary>
        /// If PreserveBoundaryShape is set, each boundary edge adds a plane through the edge, perpendicular
        /// to its triangle, to the quadrics of its vertices (Garland-Heckbert boundary constraint), weighted
        /// by this times the plane weight of a triangle. Removing a corner of the boundary ring then has a
        /// cost, while vertices on straight boundary runs can still be collapsed.
        /// </summary>
        internal double BoundaryQuadricWeight = 100;

        /// <summary> an edge can be the rim of a sheet with two sides if the normals of its triangles have a smaller dot product than this (-1: none is), see find_rims </summary>
        internal double RimDot = -0.99;

        /// <summary> the planes of BoundaryQuadricWeight without PreserveBoundaryShape: boundary vertices can move and go, but the boundary stays about where it is </summary>
        internal bool HoldBoundaryByPlanes = false;

        /// <summary>
        /// If > 0, edges whose triangle normals differ by more than this angle (degrees) are feature edges.
        /// The planes of both their triangles are added to the quadrics of the edge vertices with weight
        /// FeatureQuadricWeight, so sharp edges and corners are preserved even next to large triangles.
        /// </summary>
        public double FeatureAngle = 0;
        /// <summary> weight of the feature edge planes, relative to a triangle plane (see FeatureAngle) </summary>
        internal double FeatureQuadricWeight = 100;

        /// <summary>
        /// The optimal collapse point minimizes the quadric plus QuadricRegularization * (trace(A)/3) *
        /// |x - edge midpoint|^2. This keeps the solve well-conditioned and independent of the mesh scale
        /// (directions the planes do not constrain, eg along a flat region, stay at the midpoint), as with
        /// probabilistic quadrics (Trettner and Kobbelt 2020). Small enough not to move corners noticeably.
        /// </summary>
        internal double QuadricRegularization = 1e-6;

        /// <summary>
        /// If > 0, a collapse is only done if every point of the new triangles stays within MaxDeviation
        /// of the input surface (checked with the certified bounds of TriangleDeviationBounds, so the
        /// reduced surface is guaranteed to lie within this distance of the input). One-sided: input
        /// features thinner than the tolerance (eg a spike) can still be cut off (see MaxDeviationTwoSided).
        /// The reference is the mesh at the first reduction with MaxDeviation (so repeated ReduceTo...
        /// calls stay within MaxDeviation of the original), or the one given to SetDeviationReference.
        /// Not covered: the projection of a ProjectionTarget (Reproject) after the collapses.
        /// </summary>
        public double MaxDeviation = 0;
        /// <summary>
        /// (internal) with SampleReference: a collapse is skipped if a sample point of one of its new triangles (the
        /// centroid and the edge midpoints) is farther than this from SampleReference (a built tree, only read, so slabs share
        /// it). Not a certificate (MaxDeviation is one): a cheap filter that keeps the collapses near the reference
        /// </summary>
        internal double SampleDeviation = 0;
        internal DMeshAABBTree3 SampleReference = null;
        bool collapse_samples_far(int a, int b, Vector3d np)
        {
            Vector3d va = Vector3d.Zero, vb = Vector3d.Zero, vc = Vector3d.Zero;
            double d2max = SampleDeviation * SampleDeviation;
            for (int k = 0; k < 2; ++k) {
                int v = k == 0 ? a : b, o = k == 0 ? b : a;
                foreach (int t in mesh.VtxTrianglesFast(v)) {
                    Index3i tv = mesh.GetTriangle(t);
                    if (tv.a == o || tv.b == o || tv.c == o) continue;
                    mesh.GetTriVertices(t, ref va, ref vb, ref vc);
                    if (tv.a == v) va = np; else if (tv.b == v) vb = np; else vc = np;
                    for (int s = 0; s < 4; ++s) {
                        Vector3d p = s == 0 ? (va + vb + vc) / 3 : s == 1 ? 0.5 * (va + vb) : s == 2 ? 0.5 * (vb + vc) : 0.5 * (vc + va);
                        double d2;
                        if (SampleReference.FindNearestTriangle(p, out d2, SampleDeviation) < 0 || d2 > d2max) return true;
                    }
                }
            }
            return false;
        }

        /// <summary>
        /// If true (the default) and MaxDeviation &gt; 0, a collapse is also refused unless every point of the input surface stays
        /// within MaxDeviation of the reduced mesh, so together with MaxDeviation the two-sided (Hausdorff) distance between input
        /// and result is at most MaxDeviation; thin input features (eg a spike) are then kept. False: only the one-sided bound of
        /// MaxDeviation, which can cut off a part of the input. Every input triangle keeps
        /// the few output triangles it is certified against, and a collapse re-certifies only the input triangles that
        /// depend on its one-ring (bounds of TriangleDeviationBounds' kind, floating point; docs/design/BOUNDED_SIMPLIFICATION.md).
        /// Costs about 1.2x the time of the one-sided reduction in the median (90 Thingi10K meshes, issue #4493; 1.5x at the
        /// 95th percentile). Applies to FastCollapsePass as well.
        /// Where the second direction cannot be kept, the default reduces one-sided (DeviationIsTwoSided says so), and a value
        /// set to true by the caller throws InvalidOperationException: with a ProjectionTarget projected after the reduction
        /// (ProjectionMode AfterRefinement), with PairCoincidentVertices, with a reference from SetDeviationReference or
        /// from an earlier reduction without this direction, after MaxDeviation changed, or after the mesh was changed outside
        /// the Reducer between two reductions. A class derived from Reducer is one-sided unless it sets true.
        /// Repeated ReduceTo... calls on one Reducer keep the bound to the original.
        /// </summary>
        public bool MaxDeviationTwoSided {
            get { return two_sided_asked ?? true; }
            set { two_sided_asked = value; }
        }
        bool? two_sided_asked;
        /// <summary> (internal) what the caller set MaxDeviationTwoSided to; null: left at the default </summary>
        internal bool? MaxDeviationTwoSidedAsked => two_sided_asked;

        /// <summary>
        /// after a reduction with MaxDeviation: true if the bound was kept in both directions (see MaxDeviationTwoSided)
        /// </summary>
        public bool DeviationIsTwoSided => two_sided_active && reverseCoverage != null;

        /// <summary>
        /// FastCollapsePass only. If true, an edge whose midpoint collapse is refused by the flip / fold-over test, by MaxDeviation
        /// (with MaxDeviationTwoSided) or by PreventSelfIntersections is tried again as a collapse onto one of its two end
        /// vertices, the end of the larger angle defect (the sharper feature). Every check applies to the end position exactly as to the midpoint (constraints,
        /// flip and fold-over, MaxDeviation, MaxDeviationTwoSided, PreventSelfIntersections), so the guarantees of the options
        /// set hold for the result. It keeps features the midpoint pulls off tolerance (a spike's tip stays where it is) and
        /// reaches fewer triangles; it costs time (about 1.2x to 2.1x, median 1.5x, benchmarks/ReducerBenchmark README, "endpoint
        /// fallback"). Off by default; with it off the result is unchanged bit for bit. Deterministic (no randomness; the end
        /// order is a function of the mesh).
        /// </summary>
        public bool FastCollapseEndpointFallback = false;

        /// <summary> (benchmarks) FastCollapseEndpointFallback also tries the other end when the feature end is refused (a little fewer triangles, more time) </summary>
        internal bool FastCollapseFallbackBothEnds = false;

        /// <summary> (benchmarks) FastCollapseEndpointFallback retries only in the first round of FastCollapsePass </summary>
        internal bool FastCollapseFallbackFirstRoundOnly = false;

        /// <summary>
        /// If set, a collapse is only done if its new triangles intersect no other triangle (exact test,
        /// ExactTriangleIntersection.IntersectsBeyondShared, against a grid of the current triangles), so
        /// the reduction cannot push the surface through nearby parts of itself (thin walls, narrow gaps).
        /// Folds are prevented by the usual flip check. Also rejects a 6-to-4 closed-shell collapse that would invert or flatten the shell.
        /// A collapse is also refused if a separate part of the mesh (a small hollow space, a loose shell) would lie on the other side of
        /// the surface after it, which leaves no intersection (parts that already cross the surface are not judged). Costs about 2-3x the reduction time.
        /// The projection after the reduction (ProjectionMode AfterRefinement) leaves a vertex where it was if moving it would make triangles
        /// intersect; the vertex is then off the projection target. A vertex also stays where it is if moving it would carry the surface past a separate part.
        /// </summary>
        public bool PreventSelfIntersections = false;

        /// <summary>
        /// Default false (the reduction is then bit for bit the one without this option). If true, vertices at one position are
        /// treated as one vertex that is stored twice: the result of an exact boolean of touching solids holds the contact
        /// (a line or a point) as sheets, each a manifold, with duplicated vertices at the same positions (ExactMeshBoolean.Contacts).
        /// Without the option the two sheets are different vertices and the exact self-intersection check counts the other sheet as a
        /// triangle the new ones must not touch, so no collapse that keeps the surface on the contact is possible and a contact
        /// line of m positions keeps about 12 m triangles (benchmarks/SolidBooleanBenchmark/README.md, "limit"). With it:
        /// <list type="bullet">
        /// <item><description>an edge whose two ends each have exactly one twin vertex and whose twin edge exists is collapsed together with
        /// its twin edge, both to the same new position: the sheets stay exactly coincident (no gap, no crossing). The quadrics of
        /// both sheets are added for the position and the priority; every check (flip, fold-over, MinCollapseTriangleQuality,
        /// MaxDeviation, the exact self-intersection check) is made for both sheets and both must pass, else neither collapses;</description></item>
        /// <item><description>an edge with one end that has twins (and one that has none) collapses onto the end with twins, which stays where it is;</description></item>
        /// <item><description>any other edge with an end that has twins (no twin edge, three or more vertices at the position, the ends adjacent to
        /// the twin edge's) is not collapsed; so is one with a bowtie or boundary end in a pair;</description></item>
        /// <item><description>with PreventSelfIntersections the sheets count as touching, not intersecting, where they share a position (the
        /// triangles' vertices at one position are the same vertex for the check): the check still refuses a new triangle that crosses
        /// the other sheet or touches it anywhere else.</description></item>
        /// </list>
        /// The positions are taken at the start of each reduction (exact equality of the coordinates). Throws InvalidOperationException
        /// at the start of a reduction with MaxDeviationTwoSided, with edge constraints, or with the internal KeepClearOf. A mesh
        /// with no two vertices at one position reduces as without it. A pair collapse removes up to four triangles at once, so a
        /// triangle or vertex count target can be undershot by up to two triangles / one vertex.
        /// </summary>
        public bool PairCoincidentVertices = false;

        /// <summary>
        /// (internal) a mesh the reduced mesh must not touch: a collapse whose new triangles intersect a triangle of it
        /// (exact tests, ExactTriangleIntersection.Intersects, shared points count) is skipped. Needs the tree to be
        /// built and current; it is only read, so one tree can serve several Reducers (PartitionedReduction slabs).
        /// The alpha wrap simplification uses it with the wrap's input, so the simplified wrap still encloses it.
        /// </summary>
        internal DMeshAABBTree3 KeepClearOf = null;
        /// <summary>
        /// (internal, with KeepClearOf) true (default): a collapse is also skipped if the region between the old and the new
        /// surface meets KeepClearOf (TetrahedraMeet over the tetrahedra (old triangle, new position) of both one-rings), so
        /// a collapse cannot jump over a part of it that its new triangles do not touch. False: the end state only (before
        /// the fix of issue 743). The guarantee is an induction: it assumes the mesh starts clear of KeepClearOf (the raw
        /// alpha wrap does: it never touches its input) and enclosing it; every accepted collapse then keeps both.
        /// </summary>
        internal bool KeepClearOfSwept = true;
        /// <summary>
        /// If true (default), a collapse is also rejected if one of its new triangles turns away from the input surface
        /// it stands for: its unit normal must have a positive dot with the reference normal of its corners, the sum of
        /// the area-weighted input normals each corner has absorbed (summed on every collapse). The usual flip check
        /// compares with the current triangle only, so a chain of collapses, each turning a normal by less than 90
        /// degrees, can fold the surface over (meshoptimizer issue 346). Where the absorbed normals nearly cancel (a
        /// sharp crease, the rim of a thin plate: the reference shorter than ReferenceNormalMinLength of their summed
        /// lengths) the reference says nothing, and only the usual flip check applies.
        /// Also rejects a 6-to-4 closed-shell collapse that would invert or flatten the shell.
        /// The references are taken from the mesh at the start of each reduction, like the quadrics. False gives the
        /// reductions of upstream geometry3Sharp.
        /// </summary>
        public bool PreventFoldOver = true;
        /// <summary>
        /// A collapse is refused if it creates a triangle with an area below this fraction of the squared diagonal of the
        /// bounds of the mesh (at the start of the reduction) that is smaller than the triangle it replaces. 1e-12 is the
        /// degenerate area of <c>MeshRobustRepair.NotCleanReason</c>: a clean input stays free of degenerate triangles (a small
        /// triangle in a large mesh can fall below it although its shape is good, so MinCollapseTriangleQuality does not catch it).
        /// Default 1e-12 (on also without PreventSelfIntersections: the plain path has no self-intersection
        /// guard, its clean results depend on the collapse order, and the floor lowers its not-clean share in every order tested).
        /// 0 turns it off (upstream 1.0.324 behaviour). The bound is taken from the
        /// bounds of the mesh the Reducer starts on, so PartitionedReducer applies it with the bounds of each slab (a slab's floor is
        /// not above the floor of the whole mesh; that result is deterministic for a given slab count, not equal to the serial one).
        /// It is not combined with CollapseQualityAgainstWorst: a collapse that exception allows is still refused if it breaks the floor.
        /// </summary>
        internal double MinCollapseTriangleAreaRelative = 1e-12;

        /// <summary>
        /// A closed component whose volume is below this share of the cube of the diagonal of its own bounds (default 1e-9; 0 switches it off) is left
        /// untouched by the reduction: none of its triangles is collapsed, moved or projected (also in <see cref="PartitionedReducer"/>; the constraints are not changed). Such a
        /// component has no solid (a flat pillow of two coincident faces, a sliver closed by a repair); its orientation is the sign of a rounding-noise
        /// volume, and a collapse can flip it, which the exact nonzero rule then reads as an inside-out component (PrintPrep model 78533). A thin
        /// solid above the threshold is reduced as before. The threshold is relative to the diagonal, so a long thin rod is below it earlier than a flat
        /// plate (a box of 1 x 1.5e-5 x 1.5e-5 is left untouched). Open components are not affected.
        /// </summary>
        internal double MinComponentVolumeRelative = 1e-9;
        /// <summary>
        /// (PreventFoldOver) a new triangle with two boundary edges, eg one on three consecutive vertices of a straight
        /// border after an interior vertex was collapsed onto the border, must have a dot of more than this with its
        /// reference normal (default 0.7, about 45 degrees), not just a positive one: such a triangle can stand at right
        /// angles to the surface (a wall along the border) and still pass the sign test, as the reference of border
        /// vertices tilts towards the border. (Triangles with one boundary edge, eg all of a band one cell wide, need only
        /// the positive dot.)
        /// </summary>
        internal double BoundaryTriangleMinNormalDot = 0.7;
        /// <summary>
        /// (PreventFoldOver) the reference normal of a triangle is used only if its length is at least this fraction of
        /// the summed lengths of the normals it was summed from (default 0.25: they spread by less than about 150
        /// degrees); otherwise they nearly cancel and the sign of a dot with it is noise
        /// </summary>
        internal double ReferenceNormalMinLength = 0.25;

        /// <summary>
        /// (tests, benchmarks) the MaxDeviation check also uses the patch bound of TriangleDeviationBounds (PatchBound with
        /// PatchTouchingEdges): a new triangle that spans many reference triangles of a flat region is certified in one step
        /// instead of being split down to their size (issue 1317: 76 s for a flat-faced cube of 4332 triangles); tried where the
        /// reference triangles are at least MaxDeviation in size (PatchMinTargetSize). Read when the deviation reference is set.
        /// The check accepts at least the collapses it accepted before, and more only where the old check gave up at
        /// MaxDeviationDepth: a new triangle larger than about 1000 MaxDeviation over a flat region (eg a flat face at a
        /// tolerance of 1e-4 of its size) was refused although it lies within the tolerance. False: the check as before
        /// </summary>
        internal bool DeviationPatchBound = true;
        /// <summary>
        /// (tests, benchmarks) the MaxDeviation check first asks the flat regions of the reference (TriangleDeviationBounds.PrepareFlatRegions):
        /// a new triangle on a flat face costs a few border edges of the face instead of all reference triangles below it
        /// </summary>
        internal bool DeviationFlatRegions = true;
        /// <summary> (tests) new triangles that a flat region certified </summary>
        internal long DeviationFlatCertified => deviationBounds == null ? 0 : deviationBounds.FlatCertified;
        /// <summary> subdivision depth for the MaxDeviation check; deeper certifies more collapses </summary>
        internal int MaxDeviationDepth = 10;
        /// <summary> (internal) the MaxDeviation check of a collapse splits the triangles it certifies across threads (the answer is the same) </summary>
        internal bool ParallelDeviationCheck = true;
        /// <summary> (tests) the parallel walks of the check that went past the warm-up </summary>
        internal long DeviationParallelHandoffs => deviationBounds == null ? 0 : deviationBounds.ParallelHandoffs;

        /// <summary>
        /// (tests, benchmarks) share the tree queries of one collapse's MaxDeviation check between its samples and
        /// its triangles' IsWithin calls (they share corners and edge midpoints); the answers are the same either way
        /// </summary>
        internal bool ShareDeviationQueries = true;

        /// <summary>
        /// if true (default), boundary vertices are not moved: a collapse involving a boundary vertex keeps
        /// it at its position (if both ends are boundary vertices, one of them is kept), and
        /// boundary planes are added to the quadrics (BoundaryQuadricWeight). You probably want this.
        /// </summary>
        public bool PreserveBoundaryShape = true;

		// [RMS] this is a debugging aid, will break to debugger if these edges are touched, in debug builds
		public List<int> DebugEdges = new List<int>();

		/// <summary> if a projection target is set, we can project onto it in different ways </summary>
		public enum TargetProjectionMode
		{
			NoProjection,           // disable projection
			AfterRefinement,        // do all projection after reducing
			Inline                  // projection is computed before evaluating quadrics, so
                                    // we are properly evaluating QEM error of result
		}
		/// <summary> when vertices are projected onto the projection target. Default AfterRefinement </summary>
		public TargetProjectionMode ProjectionMode = TargetProjectionMode.AfterRefinement;

		// this just lets us write more concise tests below
		bool EnableInlineProjection { get { return ProjectionMode == TargetProjectionMode.Inline; } }

		// set to true to print profiling info to console
		public bool ENABLE_PROFILING = false;


		/// <summary> simplify mesh m in place </summary>
		public Reducer(DMesh3 m) : base(m)
		{
		}
		protected Reducer()        // for subclasses that extend our behavior
		{
		}


		/// <summary> optional surface the vertices are projected onto (see ProjectionMode); null by default </summary>
		public void SetProjectionTarget(IProjectionTarget target)
		{
			this.target = target;
		}




        protected double MinEdgeLength = double.MaxValue;
        protected int TargetCount = int.MaxValue;
        protected double MaxQuadricError = double.MaxValue;
        bool enforceQuadricBudget;

        // set around the collapses of the queue loop of a plain Reducer, which tells apart only "collapsed", "too far outside" (queued
        // again) and the rest: a collapse that the mesh would refuse may then be dropped before the dear checks, see CollapseEdge
        bool askMeshFirst;
        /// <summary> (tests) false: the dear checks run first, as the reference for the results </summary>
        internal bool MeshRefusalFirst = true;
        /// <summary> (tests) the collapses dropped by the mesh's tests before the dear checks </summary>
        internal long RefusedByMeshFirst;
        protected enum TargetModes
        {
            TriangleCount, VertexCount, MinEdgeLength, MaxQuadricError
        }
        protected TargetModes ReduceMode = TargetModes.TriangleCount;



        /// <summary>
        /// (opt-in prototype) When true, DoReduce() records every accepted collapse (iKeep, iCollapse)
        /// in <see cref="CollapseLog"/> so a caller can trace bad output triangles back to their ancestor vertices.
        /// Default false (zero overhead).
        /// </summary>
        internal bool RecordCollapseLog = false;

        /// <summary>
        /// Accepted collapses (a = kept vertex id, b = removed vertex id) recorded during the last DoReduce()
        /// when <see cref="RecordCollapseLog"/> is true; null otherwise.
        /// </summary>
        internal List<Index2i> CollapseLog { get { return collapseLog; } }
        List<Index2i> collapseLog;
        /// <summary> where the kept vertex of each collapse in <see cref="CollapseLog"/> was put </summary>
        internal List<Vector3d> CollapsePositions { get { return collapsePositions; } }
        List<Vector3d> collapsePositions;

        /// <summary>
        /// (opt-in prototype) When non-null and <see cref="PreventSelfIntersections"/> is true,
        /// the self-intersection triangle grid and check run only for collapses touching a marked vertex (propagating
        /// marks to kept vertices on collapse). An empty or all-false array skips triangle-grid construction and
        /// self-intersection checks while still enforcing <see cref="KeepClearOf"/> if set. Default null (full check).
        /// </summary>
        internal bool[] LocalizedSelfIntersectionVertices = null;

        /// <summary>
        /// (opt-in prototype) When non-null, <see cref="SampleDeviation"/> and <see cref="MaxDeviation"/>
        /// checks run only for collapses touching a marked vertex (propagating marks on collapse). Default null (all collapses).
        /// </summary>
        internal bool[] LocalizedDeviationVertices = null;

        // Working copies & spatial index state for localized checks (reset per reduction; caller arrays are never mutated)
        bool[] localSiVerts;
        bool[] localDevVerts;
        bool[] triInGrid;
        List<AxisAlignedBox3d> localSiBoxes;
        AxisAlignedBox3d localSiUnion;
        double localSiPad;
        bool localSiFullFallback;
        internal int LocalSiGridExpansions;
        const int MaxLocalSiGridExpansions = 8;

	}





	/// <summary>
	/// Stores quadratic function that evaluates distance to plane,
	/// in minimal 10-coefficient form, following http://mgarland.org/files/papers/qtheory.pdf
	/// - symmetric matrix A
	/// - vector b
	/// - constant c
	/// </summary>
	public struct QuadricError {
		public double Axx, Axy, Axz, Ayy, Ayz, Azz;
		public double bx, by, bz;
		public double c;

		public static readonly QuadricError Zero = new QuadricError() {
			Axx = 0, Axy = 0, Axz = 0, Ayy = 0, Ayz = 0, Azz = 0, bx = 0, by = 0, bz = 0, c = 0
		};

		public QuadricError(ref Vector3d n, ref Vector3d p) {
			Axx = n.x * n.x;
			Axy = n.x * n.y;
			Axz = n.x * n.z;
			Ayy = n.y * n.y;
			Ayz = n.y * n.z;
			Azz = n.z * n.z;
			bx = by = bz = c = 0;
			Vector3d v = multiplyA(ref p);
			bx = -v.x; by = -v.y; bz = -v.z;
			c = p.Dot(ref v);
		}
		public QuadricError(ref QuadricError a, ref QuadricError b) {
			Axx = a.Axx + b.Axx;
			Axy = a.Axy + b.Axy;
			Axz = a.Axz + b.Axz;
			Ayy = a.Ayy + b.Ayy;
			Ayz = a.Ayz + b.Ayz;
			Azz = a.Azz + b.Azz;
			bx = a.bx + b.bx;
			by = a.by + b.by;
			bz = a.bz + b.bz;
			c = a.c + b.c;
		}


		public void Add(double w, ref QuadricError b) {
			Axx += w * b.Axx;
			Axy += w * b.Axy;
			Axz += w * b.Axz;
			Ayy += w * b.Ayy;
			Ayz += w * b.Ayz;
			Azz += w * b.Azz;
			bx += w * b.bx;
			by += w * b.by;
			bz += w * b.bz;
			c += w * b.c;
		}


		/// <summary>
		/// returns pAp + 2*dot(p,b) + c
		/// </summary>
		public double Evaluate(ref Vector3d pt) {
			double x = Axx * pt.x + Axy * pt.y + Axz * pt.z;
			double y = Axy * pt.x + Ayy * pt.y + Ayz * pt.z;
			double z = Axz * pt.x + Ayz * pt.y + Azz * pt.z;
			return (pt.x * x + pt.y * y + pt.z * z) +
					 2.0 * (pt.x * bx + pt.y * by + pt.z * bz) + c;
		}


		Vector3d multiplyA(ref Vector3d pt) {
			double x = Axx * pt.x + Axy * pt.y + Axz * pt.z;
			double y = Axy * pt.x + Ayy * pt.y + Ayz * pt.z;
			double z = Axz * pt.x + Ayz * pt.y + Azz * pt.z;
			return new Vector3d(x, y, z);
		}



		/// <summary>
		/// minimizer of the quadric + lambda * |x - center|^2, with lambda = lambdaRel * trace(A)/3:
		/// always well-conditioned and scale independent; directions the quadric does not constrain stay
		/// at center. Returns false, with result untouched, for an empty quadric, a nearly singular one, and where the
		/// solution leaves the double range: 1/det is 0 or infinity, or the products below overflow (from about L = 1e45 for
		/// area-weighted planes). The Reducer then takes an endpoint or the midpoint of the edge.
		/// </summary>
		public bool OptimalPoint(ref Vector3d result, Vector3d center, double lambdaRel) {
			double scale = (Axx + Ayy + Azz) / 3;
			if (!(scale > 0 && scale <= double.MaxValue))
				return false;
			// The solution x = -(A + lambda I)^-1 (b - lambda c) does not change if A, b and lambda are multiplied by the same factor: by a power
			// of two (exact) that brings trace(A)/3 into [1, 2), so that the products and the determinant below stay in the double range
			// whatever the size of the mesh (with area weights A is the squared extent, det its sixth power: they overflowed from an extent of 2^150
			// and underflowed below 2^-150, where the old code returned the origin of the quadric or refused)
			double norm = Reducer.pow2(-Reducer.exponent_of(scale));
			QuadricError r = this;
			if (norm != 1) {
				r.Axx *= norm; r.Axy *= norm; r.Axz *= norm; r.Ayy *= norm; r.Ayz *= norm; r.Azz *= norm;
				r.bx *= norm; r.by *= norm; r.bz *= norm;
				scale *= norm;
			}
			double lambda = lambdaRel * scale;
			r.Axx += lambda; r.Ayy += lambda; r.Azz += lambda;
			double a11 = r.Azz * r.Ayy - r.Ayz * r.Ayz;
			double a12 = r.Axz * r.Ayz - r.Azz * r.Axy;
			double a13 = r.Axy * r.Ayz - r.Axz * r.Ayy;
			double a22 = r.Azz * r.Axx - r.Axz * r.Axz;
			double a23 = r.Axy * r.Axz - r.Axx * r.Ayz;
			double a33 = r.Axx * r.Ayy - r.Axy * r.Axy;
			double det = (r.Axx * a11) + (r.Axy * a12) + (r.Axz * a13);
			if (!(Math.Abs(det) > 1e-18 * scale * scale * scale))
				return false;
			det = 1.0 / det;
			// 0 would give a point of zeros; an infinite 1/det ends in the check of the solution below
			if (det == 0)
				return false;
			// x = -(A + lambda I)^-1 (b - lambda c); then proximal steps with c = x, which converge to the
			// exact minimizer in the directions the quadric constrains (factor lambda/eigenvalue per step)
			// and keep the others at center
			Vector3d cur = center;
			for (int k = 0; k < 3; ++k) {
				double rx = r.bx - lambda * cur.x, ry = r.by - lambda * cur.y, rz = r.bz - lambda * cur.z;
				cur = new Vector3d(
					-(a11 * rx + a12 * ry + a13 * rz) * det,
					-(a12 * rx + a22 * ry + a23 * rz) * det,
					-(a13 * rx + a23 * ry + a33 * rz) * det);
			}
			if (MathUtil.IsFinite(cur.x) == false || MathUtil.IsFinite(cur.y) == false || MathUtil.IsFinite(cur.z) == false)
				return false;
			result = cur;
			return true;
		}

		public bool OptimalPoint(ref Vector3d result) {
			double a11 = Azz * Ayy - Ayz * Ayz;
			double a12 = Axz * Ayz - Azz * Axy;
			double a13 = Axy * Ayz - Axz * Ayy;
			double a22 = Azz * Axx - Axz * Axz;
			double a23 = Axy * Axz - Axx * Ayz;
			double a33 = Axx * Ayy - Axy * Axy;
			double det = (Axx * a11) + (Axy * a12) + (Axz * a13);
			// relative to the size of A (trace/3 for the positive semidefinite A of plane quadrics): with area
			// weights A is L^2 and det is L^6, so an absolute threshold refuses every small quadric. A factor on A
			// does not change the decision while det and 1/det are in the double range; beyond that (size above about
			// 6e102 or below about 2e-103) it refuses, as the inverse would be 0 or infinity, which is no solution. It also
			// refuses if the solution itself is not finite, with b out of range or too large for this A.
			// Against the old absolute threshold: the same for trace 3, otherwise (trace/3)^3 times it, so 1000 unit
			// planes of tilt 1e-7 are refused now, which the old code solved.
			double size = (Math.Abs(Axx) + Math.Abs(Ayy) + Math.Abs(Azz)) / 3;
			double inverse = 1.0 / det;
			if (Math.Abs(det) > 1000.0*MathUtil.Epsilon * size * size * size && MathUtil.IsFinite(inverse) && inverse != 0) {
				a11 *= inverse; a12 *= inverse; a13 *= inverse;
				a22 *= inverse; a23 *= inverse; a33 *= inverse;				
				double x = a11 * bx + a12 * by + a13 * bz;
				double y = a12 * bx + a22 * by + a23 * bz;
				double z = a13 * bx + a23 * by + a33 * bz;
                if (MathUtil.IsFinite(x) == false || MathUtil.IsFinite(y) == false || MathUtil.IsFinite(z) == false)
                    return false;
                result = new Vector3d(-x, -y, -z);
                return true;
			} else {
                return false;
			}

		}

	}




}
