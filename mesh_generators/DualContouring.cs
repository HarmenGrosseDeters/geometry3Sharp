// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Concurrent;
using System.Collections.Generic;

namespace g3
{
    /// <summary>
    /// Dual Contouring (Ju et al. 2002) of an implicit function on a uniform grid.
    /// One vertex per cell, placed by minimizing a QEF built from the surface points and normals
    /// ("Hermite data") on the cell's sign-changing edges, which reproduces sharp edges and corners.
    /// On the same grid it makes about as many triangles as MarchingCubes (two per sign-changing grid edge); because
    /// it keeps sharp edges and corners, a coarser grid reaches the same accuracy there, so fewer triangles are needed
    /// for a given accuracy on sharp features.
    ///
    /// Hermite data comes from HermiteF if it is set (eg project the edge crossing onto an input mesh).
    /// Otherwise, if Implicit is set and ExactHermite is true (the default), each sign-changing edge is bisected on
    /// Implicit to the true crossing and the normal is the central-difference gradient of Implicit at that point,
    /// so the normals of the two faces of a crease do not blend (the QEF then finds the crease, QEFEigenTolerance
    /// can be low). With ExactHermite = false, or where Implicit disagrees with the sign of a grid value at an end of
    /// the edge (float rounding, imposed signs), the crossing is the linear interpolation of the grid values and the
    /// normal the gradient at it (with ExactHermite = false exactly as before 2026-11, see the notes). Without HermiteF the normals always come from Implicit, so it is
    /// needed in sparse mode too (the exact crossing then also uses it; the grid values only decide which edges cross).
    ///
    /// Each cell gets one vertex per surface patch (the patches marching cubes would create in it), as in
    /// manifold dual contouring (Schaefer et al. 2007), so thin walls and gaps do not create non-manifold edges.
    ///
    /// Sparse mode: if CandidateCells is set, only those cells (and the cells around their sign-changing
    /// edges) are contoured, and grid node values come from NodeValueF instead of sampling Implicit on the
    /// whole grid. Cell (i,j,k) spans Bounds.Min + CellSize * [i,i+1] x [j,j+1] x [k,k+1].
    ///
    /// Local refinement (sparse mode, see SetRefinement): a set of cells is replaced by cells RefineFactor
    /// times smaller. Where refined cells meet unrefined ones, the fine grid nodes on the shared faces and
    /// edges get signs topologically equivalent to the coarse face (see edge_decision / face_decision): the
    /// real field signs if they are, otherwise imposed ones. Each fine sign change on such a face then
    /// belongs to one surface patch of the coarse cell, and the polygons of fine edges on the faces of
    /// coarse cells (triangles for edges inside a coarse face) connect to that patch's vertex, as in octree
    /// dual contouring. The result stays closed and manifold.
    ///
    /// Notes:
    ///   - inside is where the field is greater than IsoValue (eg winding number); set InsideIsLess for SDFs. The
    ///     triangles face away from the inside, also around a cavity (a result of negative volume) and on open surfaces
    ///   - Supported input range (ExactHermite, the default; dense mode, ie Implicit sampled on the whole grid): neither the
    ///     size of the values of Implicit nor the size of the geometry is part of the result. The normals of Implicit, the
    ///     crossing tests and the normals of the quad diagonal choice are relative, so a level set whose gradient is far
    ///     below 2.2e-16 is contoured, and 2^k scales give the same bits: tested for the values times 2^-100 .. 2^100
    ///     (IsoValue 0), the geometry times 2^-60 .. 2^200 with values of order 1, and both together times 2^-100 .. 2^200
    ///     (a smooth field: to 2^400). A factor that is not a power of two gives the same contour up to rounding. Limits:
    ///     the grid stores the node values as float; a dense grid with a value that is not a normal float (nonzero below 2^-126 or
    ///     above about 2^127, eg +inf outside the domain or a Gaussian's tail) is stored times a power of two taken from the values at the
    ///     sign-changing edges, so the bits are the same for the values times any power of two, down to an iso value of 1e-100 and
    ///     below. A grid of normal floats is not touched, and a field whose values at the surface are normal floats gives the output it
    ///     gave before (pinned for a Gaussian tail); the output can differ from before only where values at the surface were
    ///     subnormal or clamped. Cost: one more double per node in the slabs that hold such a value. The values of one surface that
    ///     differ by more than 2^126 from each other still lose the smaller ones, far-away values that are not floats keep their sign;
    ///     the degenerate-triangle rules of creased shapes (quad splitting, the cluster test of the simplification) compare on
    ///     vectors scaled by a power of two where the fourth power of an edge would overflow or underflow (tested for a box at
    ///     2^-300 and 2^300). Sparse mode (CandidateCells, NodeValueF) and local refinement (SetRefinement) hold the same: a node
    ///     value is kept as a double with the 24 bit mantissa of a float (what a float holds is unchanged: the output of an ordinary
    ///     field keeps its bits, apart from the imposed values below) at its own exponent, so a value below 2^-126 or above 2^127 is neither lost nor clamped (infinite
    ///     values are clamped to a float as before, NaN stays NaN), and the value of an imposed sign is 1e-3 of the largest distance from
    ///     the iso value in its edge or face, not an absolute 1e-3 (tested for the values times 2^-300 .. 2^300, issue #1376). Before, an
    ///     imposed value was the float of iso -+ 1e-3: the output differs where a crossing goes through an imposed node (the interpolated point
    ///     moves; the signs, and so the topology, do not), for ordinary fields as well. With ExactHermite = false every test is absolute as before 2026-11 (a node difference,
    ///     a gradient or a quad edge below 2.2e-16 gives the middle of the edge, no normal, or the first diagonal): that
    ///     mode keeps its output bit for bit and is for fields and geometry of ordinary size.
    ///   - an ambiguous face between two single-patch cells (where the dual quads would share a non-manifold
    ///     edge) and a face between cells of different size get face vertices, so that their polygons become
    ///     fans that stay inside one cell each (Ju and Udeshi 2006, see FaceVertices): no quad is left out
    ///   - a polygon that could still not be added (no face vertex could be placed: a non-manifold edge) is left
    ///     out and counted in NonManifoldTriangles, the result then has a small hole there; this was not seen
    ///     in the measured runs (NonManifoldTriangles 0), see NonManifoldCells for refining around it
    ///   - ResolveSelfIntersections (default on) checks the result exactly and moves the vertices of intersecting
    ///     triangle pairs until none is left (SelfIntersectionFree says whether it succeeded)
    /// </summary>
    public partial class DualContouring
    {
        public ImplicitFunction3d Implicit;
        public double IsoValue = 0;
        /// <summary> inside is where the field is less than IsoValue: set it for a distance field (negative inside), else a solid comes out inside out </summary>
        public bool InsideIsLess = false;

        /// <summary> region to contour, should be large enough that the surface does not touch its border </summary>
        public AxisAlignedBox3d Bounds;
        public double CellSize = 0.1;

        /// <summary>
        /// Optional Hermite data for a sign-changing grid edge from edgeA to edgeB (edgeA is inside), with
        /// the interpolated crossing point. Return true and the surface point and normal to use, or false
        /// to fall back to the interpolated point and field gradient.
        /// Must be thread-safe if ParallelCompute is true.
        /// </summary>
        public delegate bool HermiteFunc(Vector3d edgeA, Vector3d edgeB, Vector3d crossing, out Vector3d point, out Vector3d normal);
        public HermiteFunc HermiteF = null;
        /// <summary>
        /// Lazy variant of HermiteF: only evaluates the crossing position (exact node values) when needed
        /// (not for single-hit edges), avoiding unnecessary unpropagated evaluations on open-mesh octrees.
        /// </summary>
        internal delegate bool HermiteLazyFunc(Vector3d edgeA, Vector3d edgeB, Func<Vector3d> crossingF, out Vector3d point, out Vector3d normal);
        internal HermiteLazyFunc HermiteLazyF = null;
        /// <summary>
        /// Variant of HermiteF that also gets the values of NodeValueF at the two ends (of the finer cells, that of SetRefinement), not rounded as the stored ones are:
        /// asked in place of HermiteF where both are set (sparse mode only)
        /// </summary>
        internal delegate bool HermiteValuesFunc(Vector3d edgeA, Vector3d edgeB, double valueA, double valueB, out Vector3d point, out Vector3d normal);
        internal HermiteValuesFunc HermiteValuesF = null;

        /// <summary>
        /// With HermiteF null and Implicit set: take the edge crossing by bisection of Implicit (a fixed number of
        /// halvings, so the result is scale invariant) and the normal from the central-difference gradient of Implicit
        /// there, instead of the interpolated crossing and the gradient at it. Same triangle count, sharper creases on
        /// sharp shapes, slightly less accurate on smooth ones; about 66 instead of 6 evaluations of Implicit per
        /// sign-changing edge (0 to 100% more time on cheap fields, more on expensive ones; see
        /// benchmarks/DualContouringHermite). false gives the former behaviour (interpolation).
        /// When HermiteF is set, no bisection is made (also where it returns false: the fallback stays the interpolation);
        /// ExactHermite then still selects the relative tests of the class comment ("Supported input range") for the
        /// interpolated crossing and the fallback normal. A normal returned by HermiteF is normalized with the absolute
        /// threshold 2.2e-16 in both modes.
        /// </summary>
        public bool ExactHermite = true;

        /// <summary>
        /// QEF eigenvalues below this fraction of the largest are ignored (feature sensitivity). The default 0.02
        /// (0.1 before 2026-11) suits ExactHermite; with interpolated Hermite data, whose normals blend at a crease,
        /// 0.1 was the better value, so set it when ExactHermite is false and the old output is wanted.
        /// </summary>
        public double QEFEigenTolerance = 0.02;
        internal const double LegacyQEFEigenTolerance = 0.1;
        /// <summary> vertices stay this far (relative to the cell size) inside their cell; the vertex of a block of cells merged by Simplify stays this far (relative to the size of ONE cell) inside the block, so that a feature on the block's boundary (a box face on a grid plane) keeps its place within 1 % of a cell </summary>
        public double QEFCellMargin = 0.01;

        /// <summary> sparse mode: cells to contour, in grid cell coordinates (see class comment) </summary>
        public IEnumerable<Vector3i> CandidateCells = null;
        /// <summary> sparse mode: field value at grid node (i,j,k). Called once per node. Must be thread-safe if ParallelCompute. </summary>
        public Func<Vector3i, double> NodeValueF = null;
        /// <summary>
        /// (internal) NodeValueF is a thread-safe lookup of values the caller already holds: the unrefined sparse grid calls
        /// it each time and keeps no second copy (the inserts of millions of nodes contended on one dictionary, #3201)
        /// </summary>
        internal bool NodeValuesAreStored = false;
        /// <summary>
        /// Optional unpropagated field value for coarse sparse nodes when NodeValueF may return canonical
        /// sign sentinels (WindingNumberOctree open propagation); identical to NodeValueF when null.
        /// </summary>
        internal Func<Vector3i, double> UnpropagatedNodeValueF = null;
        /// <summary> Optional unpropagated field value for fine sparse nodes under SetRefinement. </summary>
        internal Func<Vector3i, double> UnpropagatedFineNodeValueF = null;

        /// <summary>
        /// Sparse mode, optional: called for grid edges whose ends are both inside; return true if the surface
        /// leaves and re-enters along the edge (a gap narrower than a cell, invisible to the node signs).
        /// The cells there merge both sides of the gap, which can make the surfaces intersect.
        /// Counted in HiddenGapEdges; refining the grid until there are none avoids this.
        /// Called at most once per grid edge: the results are kept across FindCrossings calls, as long as Bounds.Min,
        /// CellSize and the function itself stay the same.
        /// </summary>
        public Func<Vector3d, Vector3d, bool> HiddenGapF = null;
        /// <summary>
        /// Sparse mode, optional: the same for grid edges whose ends are both outside: true if the edge
        /// crosses material thinner than a cell (a thin wall, lost or broken up by the contour). Counted in
        /// HiddenWallEdges.
        /// </summary>
        public Func<Vector3d, Vector3d, bool> HiddenWallF = null;

        public bool ParallelCompute = true;
        /// <summary>
        /// Return true to cancel. When <see cref="ParallelCompute"/> is true, this callback may be invoked concurrently from worker threads (it must be thread-safe), and exceptions thrown from it on worker threads may surface wrapped in <see cref="AggregateException"/>.
        /// </summary>
        public Func<bool> CancelF = () => { return false; };
        int runCancelled;
        bool is_cancelled_fast() { return System.Threading.Volatile.Read(ref runCancelled) != 0; }
        bool is_cancelled()
        {
            if (System.Threading.Volatile.Read(ref runCancelled) != 0) return true;
            if (CancelF != null && CancelF()) {
                System.Threading.Volatile.Write(ref runCancelled, 1);
                return true;
            }
            return false;
        }

        // outputs
        public DMesh3 Mesh;
        /// <summary> polygons that could not be added because they would create a non-manifold edge (0 where the face vertices could be placed; the result has a small hole at each) </summary>
        public int NonManifoldTriangles;
        public int HiddenGapEdges;
        public int HiddenWallEdges;
        /// <summary> the hidden gap / wall edges of the last FindCrossings (end points as passed to HiddenGapF / HiddenWallF) </summary>
        public List<HiddenEdge> HiddenEdges = new List<HiddenEdge>();
        public Vector3i CornerDimensions;
        /// <summary> time per phase of Generate (ms): sample, crossings, gaps, hermite, vertices, intersections, mesh </summary>
        public Dictionary<string, long> PhaseMilliseconds = new Dictionary<string, long>();

        /// <summary> local refinement diagnostics: interface edges / faces whose fine node signs were imposed </summary>
        public int ImposedEdges, ImposedFaces;
        /// <summary>
        /// local refinement: the unrefined cells at imposed edges / faces (grid cell coordinates). The coarse
        /// grid misses something of the field there (eg a gap or wall continues), refining them as well avoids
        /// the imposed signs.
        /// </summary>
        public List<Vector3i> ImposedCells = new List<Vector3i>();
        /// <summary>
        /// unrefined cells (grid cell coordinates) around polygons left out because they would create a
        /// non-manifold edge (see NonManifoldTriangles; empty while the face vertices of ambiguous faces can be placed).
        /// At an ambiguous face, both cells have one patch through
        /// both of its surface segments. Refining there (SetRefinement) resolves it where the field separates the
        /// segments at the finer sampling (as in Zint, Grosso, Guertler, "Resolving non-manifoldness on meshes
        /// from dual marching cubes", 2022, who refine on the trilinear interpolant).
        /// </summary>
        public List<Vector3i> NonManifoldCells = new List<Vector3i>();
        /// <summary> local refinement: fine crossings that could not be assigned to a patch of a coarse cell (should be 0) </summary>
        public int TransitionErrors;

        public struct HiddenEdge
        {
            public Vector3d A, B;
            public bool Wall;
        }


        /// <summary> largest dense grid (nodes); larger ones throw an ArgumentException </summary>
        public static long MaxGridNodes = 1L << 30;


        /// <summary>
        /// Sparse mode: replace the given cells (grid cell coordinates) by factor^3 cells each (factor a power of
        /// two). fineCandidateCells are cells of the fine grid (cell (i,j,k) spans Bounds.Min + CellSize / factor
        /// * [i,i+1] x ...) inside the refined cells where the surface may pass, fineNodeValueF the field at
        /// fine grid nodes (it is not called at nodes of the coarse grid, those come from NodeValueF). Call
        /// FindCrossings or Generate afterwards. Replaces an earlier refinement; it stays for later sparse runs (its cells and
        /// values are those of the present Bounds.Min and CellSize) until the next call or a dense run (CandidateCells null).
        /// </summary>
        public void SetRefinement(int factor, IEnumerable<Vector3i> refinedCells, IEnumerable<Vector3i> fineCandidateCells, Func<Vector3i, double> fineNodeValueF)
        {
            if (CandidateCells == null)
                throw new Exception("DualContouring: refinement requires sparse mode");
            if (factor < 2 || (factor & (factor - 1)) != 0)
                throw new ArgumentException("DualContouring: refine factor must be a power of two");
            F = factor;
            refined = new HashSet<long>(EdgeKeyComparer.Instance);
            refinedList = new List<Vector3i>();
            foreach (Vector3i c in refinedCells) {
                if (refined.Add(node_key(c)))
                    refinedList.Add(c);
            }
            fineCandidates = new List<Vector3i>(fineCandidateCells);
            FineNodeValueF = fineNodeValueF;
            UnpropagatedFineNodeValueF = null;
            crossings = null;
            searchUsed = false;     // (the search for the new cells takes over what stays the same)
        }
        Func<Vector3i, double> FineNodeValueF;
        List<Vector3i> fineCandidates;
        List<Vector3i> refinedList;

        /// <summary> (tests) true if the last FindCrossings updated incrementally from the previous refined search </summary>
        internal bool LastFindCrossingsIncremental { get; private set; }


        // Sparse mode (with or without refinement): the nodes the cells can reach must be finite, as those of a dense grid (see below).
        // Node indices are in units of h = CellSize / F: a coarse candidate cell c has the nodes F c .. F (c + 1), a fine one c .. c + 1,
        // and the cells around a crossing add one cell (at most F nodes) on each side. The position is monotonic in the index, so the
        // extremes of each axis decide.
        void check_sparse_nodes()
        {
            if (!IndicesFit())
                throw new ArgumentException("DualContouring: the cells reach over more than 2^21 grid nodes along an axis (with a refinement, of the fine grid)");
            double[] lo = { double.MaxValue, double.MaxValue, double.MaxValue }, hi = { double.MinValue, double.MinValue, double.MinValue };
            void Extend(Vector3i c, double scale, double pad)
            {
                for (int a = 0; a < 3; ++a) {
                    lo[a] = Math.Min(lo[a], scale * c[a] - pad);
                    hi[a] = Math.Max(hi[a], scale * (c[a] + 1) + pad);
                }
            }
            if (CandidateCells != null)
                foreach (Vector3i c in CandidateCells) Extend(c, F, F);
            if (F > 1 && fineCandidates != null)
                foreach (Vector3i c in fineCandidates) Extend(c, 1, F);
            for (int a = 0; a < 3; ++a) {
                if (lo[a] > hi[a]) continue;      // no cells
                double first = origin[a] + h * lo[a], last = origin[a] + h * hi[a];
                if (double.IsNaN(first) || double.IsInfinity(first) || double.IsNaN(last) || double.IsInfinity(last))
                    throw new ArgumentException("DualContouring: the cells reach a node that is not a finite number (Bounds, CellSize and the cell indices near the largest double)");
            }
        }

        /// <summary> sparse mode: whether the nodes that the cells reach (as in check_sparse_nodes) have different keys: less than 2^21 indices along each axis, and each an int </summary>
        internal bool IndicesFit()
        {
            long[] lo = { long.MaxValue, long.MaxValue, long.MaxValue }, hi = { long.MinValue, long.MinValue, long.MinValue };
            void extend(Vector3i c, long scale)
            {
                for (int a = 0; a < 3; ++a) {
                    lo[a] = Math.Min(lo[a], scale * c[a] - F);
                    hi[a] = Math.Max(hi[a], scale * (c[a] + 1L) + F);
                }
            }
            foreach (Vector3i c in CandidateCells) extend(c, F);
            if (F > 1) {
                foreach (Vector3i c in refinedList) extend(c, F);
                foreach (Vector3i c in fineCandidates) extend(c, 1);
            }
            for (int a = 0; a < 3; ++a)
                if (lo[a] <= hi[a] && (hi[a] - lo[a] >= KeyRange || lo[a] < int.MinValue || hi[a] > int.MaxValue)) return false;
            return true;
        }

        static bool IsFiniteNode(double origin, double h, double n) { double last = origin + h * (n - 1); return !(double.IsNaN(last) || double.IsInfinity(last)); }

        /// <summary>
        /// Finds the sign-changing grid edges (and in sparse mode the hidden gap / wall edges), the first part
        /// of Generate. Can be called again after SetRefinement. The next Generate uses these edges if the settings of the
        /// grid and the field are still the same, any other Generate searches itself.
        /// </summary>
        public void FindCrossings()
        {
            System.Threading.Volatile.Write(ref runCancelled, 0);
            search();
            searchedByCaller = true;
        }

        // What the crossings depend on. A field that gives other values without another Implicit or NodeValueF does not show here:
        // so a search serves one Generate only.
        struct SearchSettings
        {
            public ImplicitFunction3d Implicit;
            public double IsoValue, CellSize;
            public bool InsideIsLess, ExactHermite;
            public AxisAlignedBox3d Bounds;
            public IEnumerable<Vector3i> CandidateCells;
            public Func<Vector3i, double> NodeValueF, UnpropagatedNodeValueF, UnpropagatedFineNodeValueF;
            public Func<Vector3d, Vector3d, bool> HiddenGapF, HiddenWallF;
            public Func<Vector3i, bool> SearchWithinF;

            public bool Same(SearchSettings o)
            {
                return ReferenceEquals(Implicit, o.Implicit) && IsoValue == o.IsoValue && CellSize == o.CellSize
                    && InsideIsLess == o.InsideIsLess && ExactHermite == o.ExactHermite && Bounds == o.Bounds
                    && ReferenceEquals(CandidateCells, o.CandidateCells) && Equals(NodeValueF, o.NodeValueF)
                    && Equals(UnpropagatedNodeValueF, o.UnpropagatedNodeValueF) && Equals(UnpropagatedFineNodeValueF, o.UnpropagatedFineNodeValueF)
                    && Equals(HiddenGapF, o.HiddenGapF) && Equals(HiddenWallF, o.HiddenWallF) && Equals(SearchWithinF, o.SearchWithinF);
            }
        }
        SearchSettings search_settings()
        {
            return new SearchSettings() {
                Implicit = Implicit, IsoValue = IsoValue, CellSize = CellSize, InsideIsLess = InsideIsLess, ExactHermite = ExactHermite, Bounds = Bounds,
                CandidateCells = CandidateCells, NodeValueF = NodeValueF, UnpropagatedNodeValueF = UnpropagatedNodeValueF,
                UnpropagatedFineNodeValueF = UnpropagatedFineNodeValueF, HiddenGapF = HiddenGapF, HiddenWallF = HiddenWallF, SearchWithinF = SearchWithinF
            };
        }
        SearchSettings searched;        // of the last search
        bool searchedByCaller;          // the last search was the caller's FindCrossings, not one inside Generate
        bool searchUsed;                // a Generate has used the crossings of the last search

        // the caller searched for the present settings: Generate then gives the uniform contour
        bool caller_search_fits() { return crossings != null && searchedByCaller && searched.Same(search_settings()); }

        // a dense run has cells of one size
        void drop_refinement()
        {
            F = 1;
            refined = null; refinedList = null; fineCandidates = null;
            FineNodeValueF = UnpropagatedFineNodeValueF = null;
            incValid = false;
        }

        // Frees what Generate leaves for inspection: several hundred bytes per cell, more than Mesh. Mesh and the counts stay; the next Generate searches again, as it does after any Generate.
        internal void ReleaseWork()
        {
            incValid = searchedByCaller = searchUsed = false;
            values = null; sparseValues = null; crossings = null; edgeDecisions = null; faceDecisions = null; imposedCells = null;
            incRefined = incCandidateKeys = null; incAllCells = null; incCrossings = incInsideEdges = incOutsideEdges = null;
            genMass = genPlane = genLast = null; genCell = null; genPatches = null; genPoints = genNormals = null; builtCrossingIndex = null;
            lastCellList = new Cell[0]; VertexCrossings = null; fastGrid = null;
            faceVertices = new Dictionary<EdgeKey, int>();
            coveredTriangles = new TriangleMarks(); edgeVertexIds = new HashSet<int>(); faceVertexIds = new HashSet<int>();
        }

        void search()
        {
            if (searchUsed) incValid = false;       // (the field may have changed since that Generate: no value of the search is kept)
            crossings = null;       // (a search that is cancelled or refused leaves none of another grid)
            fastGrid = null;
            searchedByCaller = searchUsed = false;
            CertificateRun = null;
            LastFindCrossingsIncremental = false;
            if (CandidateCells == null)
                drop_refinement();
            searched = search_settings();
            keep_hidden_results();
            var timer = System.Diagnostics.Stopwatch.StartNew();
            origin = Bounds.Min;
            h = CellSize / F;
            sparse = (CandidateCells != null);
            List<Vector3i> incDelta = null;
            bool incremental = false;
            ImposedEdges = ImposedFaces = 0;
            ImposedCells = new List<Vector3i>();
            if (sparse) {
                if (NodeValueF == null)
                    throw new Exception("DualContouring: sparse mode requires NodeValueF");
                incremental = can_update_incrementally(out incDelta);
                incValid = false;
                if (!incremental) {
                    sparseValues = new ConcurrentDictionary<long, double>(EdgeKeyComparer.Instance);
                    edgeDecisions = new ConcurrentDictionary<EdgeKey, EdgeDecision>();
                    faceDecisions = new ConcurrentDictionary<EdgeKey, FaceDecision>();
                }
                imposedCells = new ConcurrentDictionary<long, Vector3i>(EdgeKeyComparer.Instance);
                CornerDimensions = Vector3i.Zero;
                check_sparse_nodes();
            } else {
                Vector3d size = Bounds.Diagonal;
                double ni = Math.Ceiling(size.x / CellSize) + 1, nj = Math.Ceiling(size.y / CellSize) + 1, nk = Math.Ceiling(size.z / CellSize) + 1;
                if (!(ni * nj * nk <= MaxGridNodes) || ni < 1 || nj < 1 || nk < 1)
                    throw new ArgumentException("DualContouring: grid of " + ni + " x " + nj + " x " + nk + " nodes is too large (or invalid)");
                if (Math.Max(ni, Math.Max(nj, nk)) > KeyRange)
                    throw new ArgumentException("DualContouring: grid of " + ni + " x " + nj + " x " + nk + " nodes has more than 2^21 along an axis");
                // the last node of each axis (origin + h (N - 1), up to one cell beyond Bounds.Max) must be finite: a grid whose corner
                // overflows has no exact predicates (ExactPredicates.Orient2d of the face vertices throws on a non-finite corner)
                if (!IsFiniteNode(origin.x, h, ni) || !IsFiniteNode(origin.y, h, nj) || !IsFiniteNode(origin.z, h, nk))
                    throw new ArgumentException("DualContouring: the grid has a node that is not a finite number (Bounds and CellSize near the largest double)");
                NI = (int)ni; NJ = (int)nj; NK = (int)nk;
                CornerDimensions = new Vector3i(NI, NJ, NK);
                sample_grid();
            }
            add_phase("sample", timer.ElapsedMilliseconds); timer.Restart();
            if (is_cancelled()) return;

            gapMilliseconds = 0;
            crossings = incremental ? find_crossings_incremental(incDelta) : find_crossings();
            if (is_cancelled()) { crossings = null; incValid = false; return; }
            if (sparse) {
                ImposedEdges = 0;
                ImposedFaces = 0;
                imposedCells = new ConcurrentDictionary<long, Vector3i>(EdgeKeyComparer.Instance);
                foreach (EdgeDecision ed in edgeDecisions.Values) {
                    if (ed.Imposed) {
                        ImposedEdges++;
                        for (int q = 0; q < 4; ++q)
                            add_imposed_cell(coarse_edge_cell(ed.E, ed.Axis, q));
                    }
                }
                foreach (FaceDecision fd in faceDecisions.Values) {
                    if (fd.Imposed) {
                        ImposedFaces++;
                        Vector3i below = fd.P; below[fd.Axis] -= 1;
                        add_imposed_cell(fd.P); add_imposed_cell(below);
                    }
                }
                var ic = new List<KeyValuePair<long, Vector3i>>(imposedCells);
                ic.Sort((x, y) => x.Key.CompareTo(y.Key));
                ImposedCells = new List<Vector3i>();
                foreach (var kv in ic) ImposedCells.Add(kv.Value);
            }
            add_phase("crossings", timer.ElapsedMilliseconds - gapMilliseconds);
            add_phase("gaps", gapMilliseconds);
        }

        void add_phase(string name, long ms)
        {
            long cur;
            PhaseMilliseconds[name] = PhaseMilliseconds.TryGetValue(name, out cur) ? cur + ms : ms;
        }


        /// <summary>
        /// Adaptive simplification (default on, opt-out): where one vertex still fits the Hermite data of a block of 2^L
        /// cells within SimplifyTolerance finest cells, the block's vertices merge, so flat and smooth regions get large
        /// triangles (see AdaptiveDualContouring and docs/internal/design/DC_ADAPTIVE_SIMPLIFICATION.md; the result stays closed,
        /// manifold and, with ResolveSelfIntersections, free of self-intersections). Applies only to the dense mode with
        /// Implicit, ExactHermite and ResolveSelfIntersections, no HermiteF, no sparse mode, refinement, hidden gap / wall
        /// functions or recording; otherwise, and with Simplify false, Generate gives the uniform contour as before. The
        /// internal inspection members (ContourCells and the like) describe the uniform contour only if it is not simplified.
        /// </summary>
        public bool Simplify = true;
        /// <summary> Simplify: largest distance of a merged vertex to the Hermite planes of its cells, in finest cells (relative, so scale invariant) </summary>
        public double SimplifyTolerance = 0.25;
        /// <summary> Simplify: the largest merged block is 2^SimplifyMaxLevel cells wide </summary>
        public int SimplifyMaxLevel = 6;

        bool simplify_applies()
        {
            return Simplify && SimplifyTolerance > 0 && SimplifyMaxLevel >= 1 && Implicit != null && HermiteF == null && HermiteLazyF == null && ExactHermite
                && ResolveSelfIntersections && CandidateCells == null && NodeValueF == null && !caller_search_fits()
                && HiddenGapF == null && HiddenWallF == null && !RecordCertificateData && !CollectDiagnostics && GenerateFinished == null
                && !RecordVertexCrossings && !SkipResolveForTests;
        }

        /// <summary>
        /// Contours the field with the present settings, also on an instance that was used before (each call samples the field
        /// again, but for the crossings of a FindCrossings just before it with the same settings). Mesh is null if CancelF stopped it before the mesh was built.
        /// </summary>
        public void Generate()
        {
            Mesh = null;
            LastGenerateUsedParallelSurface = false;
            NonManifoldTriangles = TransitionErrors = 0;
            NonManifoldCells = new List<Vector3i>();
            SelfIntersectionFree = false;
            SelfIntersectionsFound = SelfIntersectionsLeft = 0;
            ResolveMilliseconds = 0;
            CoveredTriangles = CheckedTriangles = ForcedDiagonals = EdgeVertices = 0;
            DegenerateSplitsAvoided = 0;
            FaceVertices = ClampedFaceVertices = 0;
            CertificateRun = null;
            if (Implicit == null && CandidateCells == null)     // (a dense grid samples it)
                throw new ArgumentException("DualContouring needs Implicit, or CandidateCells with NodeValueF and HermiteF");
            if (simplify_applies()) generate_simplified();
            else generate_uniform();
        }

        void generate_simplified()
        {
            // nothing of an earlier uniform contour stays
            drop_refinement();
            crossings = null;
            certificate = null;
            Diagnostics = null;
            HiddenEdges = new List<HiddenEdge>();
            HiddenGapEdges = HiddenWallEdges = ImposedEdges = ImposedFaces = 0;
            ImposedCells = new List<Vector3i>();
            var ad = new AdaptiveDualContouring() {
                Implicit = Implicit, IsoValue = IsoValue, InsideIsLess = InsideIsLess, Bounds = Bounds, CellSize = CellSize,
                Tolerance = SimplifyTolerance, MaxLevel = SimplifyMaxLevel, QEFEigenTolerance = QEFEigenTolerance, QEFCellMargin = QEFCellMargin,
                ParallelCompute = ParallelCompute, CancelF = CancelF
            };
            ad.Generate();
            Mesh = ad.Mesh;
            NonManifoldTriangles = ad.NonManifoldTriangles;
            SelfIntersectionFree = ad.SelfIntersectionFree;
            PhaseMilliseconds = new Dictionary<string, long>(ad.BasePhaseMilliseconds);
            if (ad.PhaseMilliseconds.ContainsKey("simplify")) PhaseMilliseconds["simplify"] = ad.PhaseMilliseconds["simplify"];
            DualContouring b = ad.BaseContour;
            if (b != null) {
                CornerDimensions = b.CornerDimensions;
                FaceVertices = b.FaceVertices; ClampedFaceVertices = b.ClampedFaceVertices; EdgeVertices = b.EdgeVertices;
                ForcedDiagonals = b.ForcedDiagonals; DegenerateSplitsAvoided = b.DegenerateSplitsAvoided;
                SelfIntersectionsFound = b.SelfIntersectionsFound; SelfIntersectionsLeft = b.SelfIntersectionsLeft;
                TransitionErrors = b.TransitionErrors;
                NonManifoldCells = b.NonManifoldCells; ResolveMilliseconds = b.ResolveMilliseconds;
            }
            // (the envelopes are those of the uniform contour: the check of the simplified mesh takes all of its triangles)
            CheckedTriangles = Mesh == null ? 0 : Mesh.TriangleCount;
        }

        void generate_uniform()
        {
            System.Threading.Volatile.Write(ref runCancelled, 0);
            Diagnostics = CollectDiagnostics ? new DiagnosticCounts() : null;
            coveredTriangles = new TriangleMarks();
            edgeVertexIds = new HashSet<int>();
            faceVertexIds = new HashSet<int>();
            certificate = RecordCertificateData ? new CertificateRecord() : null;
            if (searchUsed || !caller_search_fits()) {
                bool byCaller = caller_search_fits();       // (the uniform contour again, and again the next time)
                search();
                searchedByCaller = byCaller;
            }
            searchUsed = true;      // (also of a run that is cancelled now: the next one keeps no value of this search)
            if (is_cancelled() || crossings == null) return;
            var timer = System.Diagnostics.Stopwatch.StartNew();
            Action<string> phase = (name) => { add_phase(name, timer.ElapsedMilliseconds); timer.Restart(); };

            // Hermite data per crossing
            int NC = crossings.Count;
            gradientWithoutImplicit = false;
            Vector3d[] hpoints = new Vector3d[NC];
            Vector3d[] hnormals = new Vector3d[NC];
            Vector3d[] edgePoints = new Vector3d[NC];
            bool[] hasEdgePoint = (HermiteLazyF != null) ? new bool[NC] : null;
            Action<int> compute_hermite = (ci) => {
                if (is_cancelled_fast() || ((ci & 63) == 0 && is_cancelled())) return;
                GridEdge e = crossings[ci];
                Vector3i nb = e.End(F);
                Vector3d pa = node_pos(e.Start), pb = node_pos(nb);
                Vector3d hp, hn;
                // (without HermiteF an edge that HermiteValuesF finds nothing for is bisected below)
                if (!DisableParallelSurfaceForTests && HermiteLazyF == null && HermiteValuesF != null && sparse && F == 1 && NodeValuesAreStored && UnpropagatedNodeValueF == null
                    && (HermiteF != null || Implicit == null || !ExactHermite)) {
                    double va = NodeValueF(e.Start), vb = NodeValueF(nb);
                    double fa = store_value(va), fb = store_value(vb);
                    bool aIn = is_inside(fa);
                    double t = values_differ(fa, fb) ? MathUtil.Clamp((IsoValue - fa) / (fb - fa), 0, 1) : 0.5;
                    Vector3d p = Vector3d.Lerp(pa, pb, t);
                    if (HermiteValuesF(aIn ? pa : pb, aIn ? pb : pa, aIn ? va : vb, aIn ? vb : va, out hp, out hn)) {
                        hpoints[ci] = hp; hnormals[ci] = hn.Normalized; edgePoints[ci] = p;
                    } else {
                        hpoints[ci] = p; hnormals[ci] = ExactHermite ? unit_normal(gradient(p)) : gradient(p).Normalized; edgePoints[ci] = p;
                    }
                    return;
                }
                bool aInside = is_inside(node_value(e.Start));
                if (HermiteLazyF != null) {
                    Vector3d cachedP = Vector3d.Zero;
                    bool haveP = false;
                    Func<Vector3d> getP = () => {
                        if (!haveP) {
                            double fa = unpropagated_node_value(e.Start), fb = unpropagated_node_value(nb);
                            double t = values_differ(fa, fb) ? MathUtil.Clamp((IsoValue - fa) / (fb - fa), 0, 1) : 0.5;
                            cachedP = Vector3d.Lerp(pa, pb, t);
                            haveP = true;
                        }
                        return cachedP;
                    };
                    if (HermiteLazyF(aInside ? pa : pb, aInside ? pb : pa, getP, out hp, out hn)) {
                        hpoints[ci] = hp; hnormals[ci] = hn.Normalized;
                        if (haveP) {
                            edgePoints[ci] = cachedP;
                            hasEdgePoint[ci] = true;
                        }
                    } else {
                        Vector3d p = getP();
                        hpoints[ci] = p; hnormals[ci] = ExactHermite ? unit_normal(gradient(p)) : gradient(p).Normalized;
                        edgePoints[ci] = p;
                        hasEdgePoint[ci] = true;
                    }
                } else {
                    double fa = unpropagated_node_value(e.Start), fb = unpropagated_node_value(nb);
                    double t = values_differ(fa, fb) ? MathUtil.Clamp((IsoValue - fa) / (fb - fa), 0, 1) : 0.5;
                    Vector3d p = Vector3d.Lerp(pa, pb, t);
                    bool found;
                    if (HermiteValuesF != null && sparse) {
                        double va = given_node_value(e.Start), vb = given_node_value(nb);
                        found = HermiteValuesF(aInside ? pa : pb, aInside ? pb : pa, aInside ? va : vb, aInside ? vb : va, out hp, out hn);
                    } else {
                        hp = hn = Vector3d.Zero;
                        found = HermiteF != null && HermiteF(aInside ? pa : pb, aInside ? pb : pa, p, out hp, out hn);
                    }
                    if (found) {
                        hpoints[ci] = hp; hnormals[ci] = hn.Normalized; edgePoints[ci] = p;
                    } else if (ExactHermite && HermiteF == null && Implicit != null && bracketed(pa, pb, aInside)) {
                        // bisection in the parameter t of the edge (scale free: only powers of two and sign tests)
                        double lo = 0, hi = 1;
                        for (int it = 0; it < ExactBisectionSteps; ++it) {
                            double mid = 0.5 * (lo + hi);
                            Vector3d pm = Vector3d.Lerp(pa, pb, mid);
                            if (is_inside(Implicit.Value(ref pm)) == aInside) lo = mid; else hi = mid;
                        }
                        Vector3d pe = Vector3d.Lerp(pa, pb, 0.5 * (lo + hi));
                        hpoints[ci] = pe; hnormals[ci] = unit_normal(exact_gradient(pe)); edgePoints[ci] = pe;
                    } else {
                        // (ExactHermite = false keeps its output from before 2026-11, the absolute threshold of Normalized included)
                        hpoints[ci] = p; hnormals[ci] = ExactHermite ? unit_normal(gradient(p)) : gradient(p).Normalized; edgePoints[ci] = p;
                    }
                }
            };
            if (ParallelCompute)
                gParallel.ForIndex(NC, compute_hermite);
            else
                for (int ci = 0; ci < NC; ++ci) {
                    if (is_cancelled_fast() || ((ci & 63) == 0 && is_cancelled())) break;
                    compute_hermite(ci);
                }
            if (is_cancelled()) return;
            if (gradientWithoutImplicit)        // (not thrown in the loop: it may run in parallel)
                throw new ArgumentException("DualContouring needs Implicit for the normal of an edge that HermiteF gives none for");
            phase("hermite");
            if (is_cancelled()) return;

            List<Vector3d> vertexMass = null, vertexPlane = null, vertexLast = null;
            List<Cell> vertexCell = null;
            List<int> vertexPatches = null;
            HashSet<int> transitionVertices = new HashSet<int>();

            if (try_generate_parallel_surface(NC, hpoints, hnormals, edgePoints, hasEdgePoint, timer)) {
                vertexMass = genMass; vertexPlane = genPlane; vertexCell = genCell; vertexLast = genLast; vertexPatches = genPatches;
                goto AfterMeshBuild;
            }
            fastGrid = null;
            if (is_cancelled()) { Mesh = null; SelfIntersectionFree = false; return; }

            // gather crossings per cell, by local cube edge (each crossing edge touches 4 cells). Fine
            // crossings inside a face of a coarse cell are kept in a separate list of that cell.
            // (about as many cells as crossings)
            Dictionary<long, CellCrossings> cellCrossings = new Dictionary<long, CellCrossings>(Math.Min(NC, 1 << 23), EdgeKeyComparer.Instance);
            TransitionErrors = 0;
            CellCrossings[] quadrants = new CellCrossings[4 * NC];      // the cell of crossing ci in quadrant q, at 4 ci + q
            for (int ci = 0; ci < NC; ++ci) {
                if ((ci & 1023) == 0 && is_cancelled()) return;
                GridEdge e = crossings[ci];
                for (int q = 0; q < 4; ++q) {
                    Cell cell;
                    if (quadrant_cell(e, q, out cell) == false) continue;
                    long key = cell_key(cell);
                    CellCrossings cc;
                    if (cellCrossings.TryGetValue(key, out cc) == false) {
                        cc = new CellCrossings() { Cell = cell, Edges = new int[] { -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1 } };
                        cellCrossings[key] = cc;
                    }
                    quadrants[4 * ci + q] = cc;
                    int le = cell_edge_slot(cell, e, q);
                    if (le >= 0) {
                        if (cc.Edges[le] >= 0 && cc.Edges[le] != ci)
                            TransitionErrors++;
                        else
                            cc.Edges[le] = ci;
                    } else {
                        if (cc.FaceCrossings == null)
                            cc.FaceCrossings = new List<int>();
                        if (cc.FaceCrossings.Count == 0 || cc.FaceCrossings[cc.FaceCrossings.Count - 1] != ci)
                            cc.FaceCrossings.Add(ci);
                    }
                }
            }

            // vertices: one per surface patch in each cell (manifold dual contouring). The patches are the
            // ones marching cubes would create in the cell; each gets its own QEF vertex, so thin walls
            // and gaps inside a cell do not collapse into one vertex and create non-manifold edges.
            long[] cellList = new long[cellCrossings.Count];
            CellCrossings[] cellsInOrder = new CellCrossings[cellList.Length];
            cellCrossings.Keys.CopyTo(cellList, 0);
            cellCrossings.Values.CopyTo(cellsInOrder, 0);
            Array.Sort(cellList, cellsInOrder);       // deterministic vertex order
            // (the cells only: the crossings per cell are not kept alive after Generate)
            Cell[] keptCells = new Cell[cellList.Length];
            for (int idx = 0; idx < cellList.Length; ++idx) keptCells[idx] = cellsInOrder[idx].Cell;
            lastCellList = keptCells;
            int[][] cellEdgeGroup = new int[cellList.Length][];
            int[][] cellFaceGroup = new int[cellList.Length][];
            PatchVertex[][] cellPatches = new PatchVertex[cellList.Length][];
            int[][][] cellGroupCrossings = RecordVertexCrossings ? new int[cellList.Length][][] : null;
            int transitionErrors = 0;
            Action<int, CellScratch> place_vertices = (idx, scratch) => {
                if (is_cancelled_fast() || ((idx & 63) == 0 && is_cancelled())) return;
                SymmetricEigenSolver qefSolver = scratch.Solver;
                CellCrossings cc = cellsInOrder[idx];
                int[] groups;
                int[] parent = scratch.Parent;
                List<int> keys = scratch.Keys, edges = scratch.Edges;
                int nGroups = cell_patches(cc.Cell, cc.Edges, scratch, out groups);
                int[] faceGroups = null;
                if (cc.FaceCrossings != null) {
                    faceGroups = new int[cc.FaceCrossings.Count];
                    for (int i = 0; i < faceGroups.Length; ++i) {
                        int key = face_crossing_key(cc.Cell, crossings[cc.FaceCrossings[i]], parent);
                        int g = keys.IndexOf(key);
                        if (g < 0) {
                            // should not happen (the fine signs on the face are equivalent to the coarse ones);
                            // keep the mesh closed with a vertex of its own
                            System.Threading.Interlocked.Increment(ref transitionErrors);
                            g = nGroups++;
                            keys.Add(key);
                        }
                        faceGroups[i] = g;
                    }
                }
                Vector3d cmin = node_pos(cc.Cell.Min);
                double csize = h * cell_size(cc.Cell);
                PatchVertex[] patches = new PatchVertex[nGroups];
                for (int g = 0; g < nGroups; ++g) {
                    edges.Clear();
                    for (int le = 0; le < 12; ++le)
                        if (cc.Edges[le] >= 0 && groups[le] == g)
                            edges.Add(cc.Edges[le]);
                    if (faceGroups != null)
                        for (int i = 0; i < faceGroups.Length; ++i)
                            if (faceGroups[i] == g)
                                edges.Add(cc.FaceCrossings[i]);
                    if (SearchWithinF != null && edges.Count == 0) {      // (a patch of a cell at the rim without a crossing of this part: no triangle uses it)
                        patches[g].Pos = patches[g].Mass = patches[g].Centroid = patches[g].EdgeCentroid = cmin + 0.5 * csize * Vector3d.One;
                        continue;
                    }
                    bool feature;
                    patches[g].Pos = solve_qef(qefSolver, cmin, csize, edges, hpoints, hnormals, out patches[g].Mass, out patches[g].Plane, out feature);
                    foreach (int ci in edges) {
                        patches[g].Centroid += hpoints[ci];
                        if (nGroups > 1) {
                            Vector3d ep;
                            if (hasEdgePoint == null || hasEdgePoint[ci]) {
                                ep = edgePoints[ci];
                            } else {
                                GridEdge ge = crossings[ci];
                                Vector3i nb = ge.End(F);
                                double fa = unpropagated_node_value(ge.Start), fb = unpropagated_node_value(nb);
                                double t = values_differ(fa, fb) ? MathUtil.Clamp((IsoValue - fa) / (fb - fa), 0, 1) : 0.5;
                                ep = Vector3d.Lerp(node_pos(ge.Start), node_pos(nb), t);
                            }
                            patches[g].EdgeCentroid += ep;
                        }
                    }
                    int edgeCount = Math.Max(edges.Count, 1);
                    patches[g].Centroid /= edgeCount;
                    if (nGroups > 1)
                        patches[g].EdgeCentroid /= edgeCount;
                }
                if (cellGroupCrossings != null) {
                    var lists = new int[nGroups][];
                    for (int g = 0; g < nGroups; ++g) {
                        var l = new List<int>();
                        for (int le = 0; le < 12; ++le)
                            if (cc.Edges[le] >= 0 && groups[le] == g) l.Add(cc.Edges[le]);
                        if (faceGroups != null)
                            for (int i = 0; i < faceGroups.Length; ++i)
                                if (faceGroups[i] == g) l.Add(cc.FaceCrossings[i]);
                        lists[g] = l.ToArray();
                    }
                    cellGroupCrossings[idx] = lists;
                }
                cellEdgeGroup[idx] = groups;
                cellFaceGroup[idx] = faceGroups;
                cellPatches[idx] = patches;
            };
            if (ParallelCompute)
                gParallel.ForRange(cellList.Length, () => new CellScratch(), place_vertices);
            else {
                var scratch = new CellScratch();   // (one for all cells: each cell resets what it reads)
                for (int idx = 0; idx < cellList.Length; ++idx) {
                    if (is_cancelled_fast() || ((idx & 63) == 0 && is_cancelled())) break;
                    place_vertices(idx, scratch);
                }
            }
            TransitionErrors += transitionErrors;
            phase("vertices");
            if (is_cancelled()) return;

            Mesh = DMesh3.WithoutNormals();
            // (the ids are those of the patches in this order, so the cells can be filled in on several threads)
            int cellCount = cellList.Length, vertexCount = 0;
            int[] firstVertex = new int[cellCount];
            for (int idx = 0; idx < cellCount; ++idx) {
                firstVertex[idx] = vertexCount;
                vertexCount += cellPatches[idx].Length;
            }
            var masses = new Vector3d[vertexCount];
            var planes = new Vector3d[vertexCount];
            var ofCell = new Cell[vertexCount];
            var lasts = new Vector3d[vertexCount];
            var patchCounts = new int[vertexCount];
            Action<int> fill_cells = (part) => {
                if (is_cancelled()) return;
                for (int idx = part * PlanPart; idx < Math.Min(cellCount, (part + 1) * PlanPart); ++idx) {
                    CellCrossings here = cellsInOrder[idx];
                    PatchVertex[] patches = cellPatches[idx];
                    int first = firstVertex[idx];
                    for (int g = 0; g < patches.Length; ++g) {
                        int vid = first + g;
                        masses[vid] = patches[g].Mass;
                        planes[vid] = patches[g].Plane;
                        ofCell[vid] = here.Cell;
                        patchCounts[vid] = patches.Length;
                        // last resort for resolving self-intersections:
                        // - single-patch cell at the finest resolution (!vc.Coarse || F == 1): the cell center (polygons
                        //   are then squares between cell centers);
                        // - single-patch coarse cell (vc.Coarse && F > 1, whose center can be far from the surface): the
                        //   patch's crossing centroid;
                        // - multi-patch cell: halfway between the patch's in-cell grid-edge crossing centroid and the cell
                        //   center so opposing patches stay separated inside the cell even when HermiteF projects both onto
                        //   the same input triangle;
                        // - in every case, clamped strictly inside the cell with QEFCellMargin so resolve_self_intersections
                        //   can never move a vertex outside its cell (preserving Wang's disjoint-envelope invariant).
                        Cell vc = here.Cell;
                        Vector3d vcmin = node_pos(vc.Min);
                        double vcsize = h * cell_size(vc);
                        Vector3d vcenter = vcmin + 0.5 * vcsize * Vector3d.One;
                        Vector3d last = (patches.Length == 1)
                            ? ((vc.Coarse && F > 1) ? patches[g].Centroid : vcenter)
                            : Vector3d.Lerp(patches[g].EdgeCentroid, vcenter, 0.5);
                        Vector3d vlo = vcmin + QEFCellMargin * vcsize * Vector3d.One;
                        Vector3d vhi = vcmin + (1 - QEFCellMargin) * vcsize * Vector3d.One;
                        for (int c = 0; c < 3; ++c)
                            last[c] = (vlo[c] <= vhi[c] && !double.IsNaN(last[c])) ? MathUtil.Clamp(last[c], vlo[c], vhi[c]) : vcenter[c];
                        lasts[vid] = last;
                    }
                    int[] edgeVertex = cellEdgeGroup[idx];      // (the patch of each edge becomes its vertex)
                    for (int le = 0; le < 12; ++le)
                        if (edgeVertex[le] >= 0) edgeVertex[le] += first;
                    here.EdgeVertex = edgeVertex;
                    if (cellFaceGroup[idx] != null) {
                        List<int> fc = here.FaceCrossings;
                        var map = new Dictionary<int, int>();
                        for (int i = 0; i < fc.Count; ++i)
                            map[fc[i]] = first + cellFaceGroup[idx][i];
                        here.FaceVertex = map;
                    }
                }
            };
            int parts = (cellCount + PlanPart - 1) / PlanPart;
            if (ParallelCompute) gParallel.ForIndex(parts, fill_cells);
            else for (int part = 0; part < parts; ++part) fill_cells(part);
            if (is_cancelled()) { Mesh = null; SelfIntersectionFree = false; return; }
            VertexCrossings = RecordVertexCrossings ? new List<int[]>() : null;
            for (int idx = 0; idx < cellCount; ++idx)
                for (int g = 0; g < cellPatches[idx].Length; ++g) {
                    Mesh.AppendVertex(cellPatches[idx][g].Pos);
                    if (VertexCrossings != null) VertexCrossings.Add(cellGroupCrossings[idx][g]);
                }
            vertexMass = new List<Vector3d>(masses);
            vertexPlane = new List<Vector3d>(planes);
            vertexCell = new List<Cell>(ofCell);
            vertexLast = new List<Vector3d>(lasts);
            vertexPatches = new List<int>(patchCounts);

            // one polygon per crossing edge, connecting the vertices of its patches in the cells around it:
            // a quad, or a triangle for a fine edge inside a face of a coarse cell
            NonManifoldTriangles = 0;
            var nonManifoldCells = new Dictionary<long, Vector3i>(EdgeKeyComparer.Instance);
            Cell[] polyCells = new Cell[4];
            int[] poly = new int[4];
            genMass = vertexMass; genPlane = vertexPlane; genCell = vertexCell; genLast = vertexLast; genPatches = vertexPatches;
            faceVertices = new Dictionary<EdgeKey, int>();
            builtCrossingIndex = null;
            genPoints = hpoints; genNormals = hnormals;
            // What is decided about each polygon from the vertices of its cells alone is worked out ahead, a batch of polygons at a time, on several threads. The triangles are still
            // appended here, in the order of the crossings, so the mesh is the same
            PolygonPlan[] plans = ParallelCompute && NC >= PlanLeast && F == 1 && (sparse == false || NodeValuesAreStored) ? new PolygonPlan[Math.Min(NC, PlanBatch)] : null;
            for (int ci = 0; ci < NC; ++ci) {
                if ((ci & 1023) == 0 && is_cancelled()) { Mesh = null; SelfIntersectionFree = false; return; }
                GridEdge e = crossings[ci];
                if (plans != null && ci % PlanBatch == 0) {
                    int first = ci;
                    int count = Math.Min(NC - first, PlanBatch);
                    gParallel.ForIndex((count + PlanPart - 1) / PlanPart, (part) => {
                        if (is_cancelled()) return;
                        Cell[] partCells = new Cell[4];
                        int[] partPoly = new int[4];
                        Vector3d[] corners = new Vector3d[4];
                        for (int i = part * PlanPart; i < Math.Min(count, (part + 1) * PlanPart); ++i)
                            plans[i] = plan_polygon(crossings[first + i], quadrants, 4 * (first + i), vertexPatches, partCells, partPoly, corners);
                    });
                    if (is_cancelled()) { Mesh = null; SelfIntersectionFree = false; return; }
                }
                PolygonPlan plan = plans != null ? plans[ci % PlanBatch] : default(PolygonPlan);
                bool valid = true, anyFine = false, anyCoarse = false;
                for (int q = 0; q < 4 && valid; ++q) {
                    Cell cell;
                    if (quadrant_cell(e, q, out cell) == false) { valid = false; break; }
                    polyCells[q] = cell;
                    if (plan.Made) {
                        poly[q] = plan.Poly[q];
                        if (poly[q] < 0) valid = false;
                        if (cell.Coarse) anyCoarse = true; else anyFine = true;
                        continue;
                    }
                    CellCrossings cc = quadrants[4 * ci + q];
                    int le = cell_edge_slot(cell, e, q);
                    poly[q] = (le >= 0) ? cc.EdgeVertex[le] : cc.FaceVertex[ci];
                    if (poly[q] < 0) valid = false;
                    if (cell.Coarse) anyCoarse = true; else anyFine = true;
                }
                if (valid == false) {
                    if (certificate != null) certificate.Refuse(polyCells, this);
                    continue;
                }
                if (Diagnostics != null)
                    diagnose_polygon(e, poly, polyCells, anyFine && anyCoarse, vertexPatches);
                // faces around e that need a face vertex (between cells of different size or with several patches,
                // or ambiguous): the polygon becomes a fan around an edge vertex on e (Ju & Udeshi 2006)
                bool fanCovered = false;
                List<int> cycle = null;
                lastCycleFailed = false;
                if (!plan.Dual) cycle = polygon_cycle(e, poly, polyCells, out fanCovered);
                if (cycle != null) {
                    if (anyFine && anyCoarse)
                        for (int q = 0; q < 4; ++q) transitionVertices.Add(poly[q]);
                    if (emit_fan(e, ci, cycle, fanCovered, hpoints, polyCells[0]) == false)
                        add_non_manifold_cells(nonManifoldCells, polyCells);
                    else if (certificate != null)
                        certificate.Fan(e, ci, cycle, polyCells, lastFanOnEdge, lastCycleFaces, this);
                    continue;
                }
                // a polygon without face vertices: a dual polygon of four cells of one size (Theorem 2). Where a face vertex
                // it needed failed, a dual side crosses that face next to the fans of its other segment (fact (i)); at a
                // transition that is the only way here (a face between cells of two sizes always asks for one), and the
                // proof needs a fan there (fact (ii))
                if (certificate != null && lastCycleFailed)
                    certificate.Refuse(polyCells, this);
                // Wang's envelope criterion on a quad of four single-patch cells of one size, before the
                // orientation swap (it needs the counter-clockwise order): which triangulation stays inside the
                // envelope of e, so that no other covered triangle can intersect it
                int envelope = (anyFine && anyCoarse) ? EnvelopeNone : plan.Dual ? plan.Envelope : envelope_case(e, poly, polyCells, vertexPatches, new Vector3d[4]);
                if (envelope >= 0 && envelope < 4)
                    forcedVertex = poly[envelope];
                // cells are ordered counter-clockwise around the +axis direction. The polygon normal must point
                // from inside to outside, ie along +axis if the edge start corner is inside.
                if ((plan.Dual ? plan.StartInside : is_inside(node_value(e.Start))) == false) {
                    int tmp = poly[1]; poly[1] = poly[3]; poly[3] = tmp;
                }
                if (anyFine && anyCoarse) {
                    for (int q = 0; q < 4; ++q)
                        transitionVertices.Add(poly[q]);
                    // two cells around the edge can be the same coarse cell: a triangle
                    int n = 0;
                    int[] tri = new int[4];
                    for (int q = 0; q < 4; ++q)
                        if (poly[q] != poly[(q + 3) % 4])
                            tri[n++] = poly[q];
                    if (n == 3) {
                        if (Mesh.AppendTriangle(tri[0], tri[1], tri[2]) < 0) {
                            NonManifoldTriangles++;
                            add_non_manifold_cells(nonManifoldCells, polyCells);
                        }
                        continue;
                    } else if (n != 4)
                        continue;
                }
                if (emit_quad(e, ci, envelope, poly, hpoints, vertexMass, vertexPlane, vertexCell, vertexLast, vertexPatches, polyCells[0], plan.Split) == false)
                    add_non_manifold_cells(nonManifoldCells, polyCells);
            }
            CoveredTriangles = coveredTriangles.Count;
            var nmc = new List<KeyValuePair<long, Vector3i>>(nonManifoldCells);
            nmc.Sort((x, y) => x.Key.CompareTo(y.Key));
            NonManifoldCells = new List<Vector3i>();
            foreach (var kv in nmc) NonManifoldCells.Add(kv.Value);
            // face vertices left without triangles (their only fans failed): removed, not counted
            foreach (int v in new List<int>(faceVertexIds)) {
                if (Mesh.IsVertex(v) && Mesh.GetVtxEdgeCount(v) == 0) {
                    Mesh.RemoveVertex(v, false, false);
                    faceVertexIds.Remove(v);
                    FaceVertices--;
                }
            }

        AfterMeshBuild:
            Vector3d[] qefPositions = null;
            if (Diagnostics != null) {
                qefPositions = new Vector3d[Mesh.MaxVertexID];
                for (int v = 0; v < qefPositions.Length; ++v) {
                    if (Mesh.IsVertex(v) == false) continue;   // (an edge vertex rolled back)
                    qefPositions[v] = Mesh.GetVertex(v);
                    Cell c = vertexCell[v];
                    Vector3d lo = node_pos(c.Min), hi = node_pos(c.Min + cell_size(c) * Vector3i.One);
                    bool strict = true;
                    for (int k = 0; k < 3; ++k)
                        strict &= qefPositions[v][k] > lo[k] && qefPositions[v][k] < hi[k];
                    if (!strict && vertexPatches[v] > 0) Diagnostics.VerticesNotStrictlyInCell++;
                    if (vertexPatches[v] > 1) Diagnostics.MultiPatchVertices++;
                }
                Diagnostics.Vertices = qefPositions.Length;
            }
            SelfIntersectionsFound = SelfIntersectionsLeft = 0;
            Func<int, Vector3d> fallback = (v) => vertexMass[v];
            if (is_cancelled()) { Mesh = null; SelfIntersectionFree = false; return; }
            if (ResolveSelfIntersections && !SkipResolveForTests) {
                // Polygons where fine and coarse cells meet can fold (the coarse cell spans more than a quadrant
                // around a fine edge inside its face). Fallback for their vertices: the centroid of their
                // neighbours (recomputed in each round), on their dominant plane (so they stay on the
                // surface), in their cell.
                Func<int, Vector3d> ring_target = (v) => {
                    Vector3d c = Vector3d.Zero;
                    int n = 0;
                    foreach (int nb in Mesh.VtxVerticesItr(v)) { c += resolve_position(nb); n++; }
                    if (n == 0)
                        return vertexMass[v];
                    c /= n;
                    Vector3d pn = vertexPlane[v];
                    c -= (c - vertexMass[v]).Dot(pn) * pn;
                    Cell cell = vertexCell[v];
                    double size = h * cell_size(cell);
                    Vector3d cmin = node_pos(cell.Min) + QEFCellMargin * size * Vector3d.One, cmax = node_pos(cell.Min) + (1 - QEFCellMargin) * size * Vector3d.One;
                    for (int k = 0; k < 3; ++k)
                        c[k] = MathUtil.Clamp(c[k], cmin[k], cmax[k]);
                    return c;
                };
                fallback = (v) => transitionVertices.Contains(v) ? ring_target(v) : vertexMass[v];
                var resolveTimer = System.Diagnostics.Stopwatch.StartNew();
                long diagnosticMs = resolve_self_intersections(fallback, (v) => vertexLast[v]);
                ResolveMilliseconds = resolveTimer.ElapsedMilliseconds - diagnosticMs;
            }
            if (is_cancelled()) { Mesh = null; SelfIntersectionFree = false; return; }
            phase("intersections");
            if (certificate != null) {
                certificate.Finish(this);
                CertificateRun = new CertificateRunInfo { Dense = !sparse, IsoValue = IsoValue, InsideIsLess = InsideIsLess,
                    Origin = origin, CellSize = h, Corners = sparse ? Vector3i.Zero : new Vector3i(NI, NJ, NK) };
            }
            if (qefPositions != null) {
                for (int v = 0; v < qefPositions.Length; ++v)
                    if (Mesh.IsVertex(v) && Mesh.GetVertex(v) != qefPositions[v]) Diagnostics.ResolveMovedVertices++;
            }

            // (every polygon is oriented by the signs at the ends of its grid edge. The mesh is not turned over where its volume is negative: a cavity)
            phase("mesh");
            if (GenerateFinished != null)
                GenerateFinished(this);
        }

        // the vertex of one patch of a cell, with what the repair of self-intersections needs of it
        struct PatchVertex { public Vector3d Pos, Mass, Plane, Centroid, EdgeCentroid; }

        class CellCrossings
        {
            public Cell Cell;
            public int[] Edges;
            public List<int> FaceCrossings;
            public int[] EdgeVertex;                    // the vertex of each crossing edge's patch (-1: none)
            public Dictionary<int, int> FaceVertex;     // of each face crossing
        }


        // Grid nodes and cells are in fine grid coordinates (node n is at Bounds.Min + h * n, h = CellSize / F).
        // Without refinement F = 1. A coarse cell spans F x F x F fine cells from Min.
        struct Cell
        {
            public Vector3i Min;
            public bool Coarse;
            public Cell(Vector3i min, bool coarse) { Min = min; Coarse = coarse; }
        }
        int cell_size(Cell c) { return c.Coarse ? F : 1; }
        static long cell_key(Cell c) { return c.Coarse ? (node_key(c.Min) | long.MinValue) : node_key(c.Min); }

        // grid edge from node Start along +Axis, of length F (an edge of the coarse grid) or 1 (fine grid)
        struct GridEdge
        {
            public Vector3i Start;
            public int Axis;
            public bool Coarse;
            public GridEdge(Vector3i start, int axis, bool coarse) { Start = start; Axis = axis; Coarse = coarse; }
            public Vector3i End(int F) { Vector3i e = Start; e[Axis] += Coarse ? F : 1; return e; }
        }
        struct EdgeKey : IEquatable<EdgeKey>
        {
            public long Node;
            public int Code;
            public bool Equals(EdgeKey o) { return Node == o.Node && Code == o.Code; }
            public override bool Equals(object o) { return o is EdgeKey && Equals((EdgeKey)o); }
            public override int GetHashCode() { unchecked { return Node.GetHashCode() * 31 + Code; } }
        }
        EdgeKey edge_key(GridEdge e) { return new EdgeKey() { Node = node_key(e.Start), Code = e.Axis * 2 + (e.Coarse ? 1 : 0) }; }
        // key that stays the same for a coarse edge when F changes (for the hidden gap/wall results,
        // distinguished by wall so an interface edge flipping sign across SetRefinement rounds cannot reuse a stale test)
        EdgeKey stable_edge_key(GridEdge e, bool wall) {
            int code = e.Axis * 2 + (wall ? 1 : 0);
            if (e.Coarse)
                return new EdgeKey() { Node = node_key(e.Start / F), Code = code };
            return new EdgeKey() { Node = node_key(e.Start), Code = code + 18 * F };
        }

        Vector3d origin;
        double h;
        int F = 1;
        HashSet<long> refined = null;
        int NI, NJ, NK;
        float[] values;
        bool sparse;
        ConcurrentDictionary<long, double> sparseValues;
        List<GridEdge> crossings;
        ConcurrentDictionary<EdgeKey, HiddenEdge?> hiddenResults = new ConcurrentDictionary<EdgeKey, HiddenEdge?>();

        // node keys keep 21 bits of each coordinate: they are different within any 2^21 along each axis (IndicesFit), and node_of reads
        // them back in [-2^20, 2^20)
        const int KeyBias = 1 << 20, KeyRange = 1 << 21;
        static long node_key(Vector3i n) {
            return ((n.x + (long)KeyBias) & 0x1FFFFF) | (((n.y + (long)KeyBias) & 0x1FFFFF) << 21) | (((n.z + (long)KeyBias) & 0x1FFFFF) << 42);
        }

        static Vector3i node_of(long key) {
            return new Vector3i((int)(key & 0x1FFFFF) - KeyBias, (int)((key >> 21) & 0x1FFFFF) - KeyBias, (int)((key >> 42) & 0x1FFFFF) - KeyBias);
        }

        Vector3d node_pos(Vector3i n) { return origin + h * new Vector3d(n.x, n.y, n.z); }
        // v times the power of two that brings its largest component into [1, 2). The scaling is exact for every component within
        // 2^1022 of the largest (a smaller one becomes subnormal and may round), so for vectors without such a spread the direction
        // of v and the sign of a dot product of two scaled vectors are those of the unscaled ones, without overflow of the products.
        internal static Vector3d pow2_scaled(Vector3d v)
        {
            double m = Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
            if (!(m > 0) || double.IsInfinity(m)) return v;
            long bits = BitConverter.DoubleToInt64Bits(m);
            int k = (int)((bits >> 52) & 0x7FF) - 1023;
            if (k == -1023) {
                // subnormal: its exponent after an exact scaling by 2^64
                bits = BitConverter.DoubleToInt64Bits(m * 18446744073709551616.0);
                k = (int)((bits >> 52) & 0x7FF) - 1023 - 64;
            }
            return new Vector3d(ExactPoint3.ScaleB(v.x, -k), ExactPoint3.ScaleB(v.y, -k), ExactPoint3.ScaleB(v.z, -k));
        }

        // The unit vector of a gradient of any magnitude. The size of a gradient is the scale of the field's values over the scale of
        // the geometry, and neither is part of the level set. Where Vector3d.Normalized applies (a length above its absolute
        // threshold, squares that do not overflow) it is used, so those normals keep their bits; otherwise the gradient is scaled
        // by a power of two first.
        internal static Vector3d unit_normal(Vector3d g)
        {
            double len = g.Length;
            if (len > MathUtil.Epsilon && !double.IsInfinity(len)) return g.Normalized;
            Vector3d w = pow2_scaled(g);
            double wl = w.Length;
            if (!(wl > 0) || double.IsInfinity(wl)) return Vector3d.Zero;      // a zero, NaN or infinite gradient: no normal
            double inv = 1.0 / wl;
            return new Vector3d(w.x * inv, w.y * inv, w.z * inv);
        }

        // The triangle normal with edges of any length: the unit edge vectors come from unit_normal, so an edge below the absolute
        // threshold of Vector3d.Normalize (2.2e-16, a contour of very small geometry) still has a direction. The cross product of the
        // two unit vectors is normalized as there, so the normal of every other triangle keeps its bits.
        internal static Vector3d triangle_normal(Vector3d v1, Vector3d v2, Vector3d v3)
        {
            Vector3d n = unit_normal(v2 - v1).Cross(unit_normal(v3 - v2));
            n.Normalize();
            return n;
        }

        // The same with the absolute threshold for the edges, as MathUtil.Normal had it before #4412: for ExactHermite = false
        static Vector3d triangle_normal_before(Vector3d v1, Vector3d v2, Vector3d v3)
        {
            Vector3d n = (v2 - v1).Normalized.Cross((v3 - v2).Normalized);
            n.Normalize();
            return n;
        }

        // Do two node values differ enough to interpolate the crossing between them? With ExactHermite any difference counts (the
        // size of the values is not part of the level set). With ExactHermite = false the test is the absolute one from before
        // 2026-11, as that path's documented output: a smaller difference puts the crossing at the middle of the edge.
        // A NaN value or two infinite ones do not differ in either mode (the middle of the edge, as before).
        bool values_differ(double fa, double fb) { return values_differ(fa, fb, ExactHermite); }
        internal static bool values_differ(double fa, double fb, bool relative)
        {
            return Math.Abs(fb - fa) > (relative ? 0 : MathUtil.Epsilon);
        }

        bool is_inside(double f) { return InsideIsLess ? f < IsoValue : f > IsoValue; }

        static int fdiv(int a, int b) { return a >= 0 ? a / b : -((-a + b - 1) / b); }
        static int fmod(int a, int b) { int m = a % b; return m < 0 ? m + b : m; }
        static Vector3i fdiv(Vector3i a, int b) { return new Vector3i(fdiv(a.x, b), fdiv(a.y, b), fdiv(a.z, b)); }
        static Vector3i axis_vec(int axis, int len) { Vector3i v = Vector3i.Zero; v[axis] = len; return v; }

        // the 4 cells around a grid edge, counter-clockwise around the +axis direction (q = 0..3)
        static readonly int[] edge_du = { -1, 0, 0, -1 }, edge_dv = { -1, -1, 0, 0 };
        bool quadrant_cell(GridEdge e, int q, out Cell cell) {
            int u = (e.Axis + 1) % 3, v = (e.Axis + 2) % 3;
            Vector3i p = e.Start;
            if (e.Coarse) {
                p[u] += F * edge_du[q]; p[v] += F * edge_dv[q];
                cell = new Cell(p, true);
                return cell_exists(p / F);
            }
            p[u] += edge_du[q]; p[v] += edge_dv[q];
            Vector3i blk = fdiv(p, F);
            cell = is_refined(blk) ? new Cell(p, false) : new Cell(F * blk, true);
            return true;
        }
        // index (0..11) of the grid edge inside the q'th cell around it: axis*4 + lu + 2*lv, where (lu,lv)
        // are the edge's local coordinates along the other two axes (u = axis+1, v = axis+2)
        static int edge_local_index(int axis, int q) {
            return axis * 4 + (-edge_du[q]) + 2 * (-edge_dv[q]);
        }
        // the local edge (0..11) of the cell that the crossing edge e (q'th cell around it) lies on, or -1 for
        // a fine edge inside a face of a coarse cell
        int cell_edge_slot(Cell cell, GridEdge e, int q) {
            if (cell.Coarse == false || e.Coarse)
                return edge_local_index(e.Axis, q);
            Vector3i rel = e.Start - cell.Min;
            int u = (e.Axis + 1) % 3, v = (e.Axis + 2) % 3;
            if (fmod(rel[u], F) == 0 && fmod(rel[v], F) == 0)
                return edge_local_index(e.Axis, q);
            return -1;
        }
        static Vector3i local_offset(int lc) {
            return new Vector3i(lc & 1, (lc >> 1) & 1, (lc >> 2) & 1);
        }

        // local cube corners are numbered x + 2y + 4z
        static int local_corner(int axis, int ca, int cu, int cv) {
            int[] c = new int[3];
            c[axis] = ca; c[(axis + 1) % 3] = cu; c[(axis + 2) % 3] = cv;
            return c[0] + 2 * c[1] + 4 * c[2];
        }
        static readonly Index2i[] cube_edge_corners = make_cube_edges();
        static Index2i[] make_cube_edges() {
            Index2i[] edges = new Index2i[12];
            for (int axis = 0; axis < 3; ++axis)
                for (int lv = 0; lv < 2; ++lv)
                    for (int lu = 0; lu < 2; ++lu)
                        edges[axis * 4 + lu + 2 * lv] = new Index2i(local_corner(axis, 0, lu, lv), local_corner(axis, 1, lu, lv));
            return edges;
        }
        // 6 faces, corners in cyclic order
        static readonly Index4i[] cube_faces = make_cube_faces();
        static Index4i[] make_cube_faces() {
            Index4i[] faces = new Index4i[6];
            for (int axis = 0; axis < 3; ++axis)
                for (int side = 0; side < 2; ++side)
                    faces[2 * axis + side] = new Index4i(local_corner(axis, side, 0, 0), local_corner(axis, side, 1, 0),
                                                         local_corner(axis, side, 1, 1), local_corner(axis, side, 0, 1));
            return faces;
        }

        /// <summary> recording for AdaptiveDualContouring: the crossing indices (into the Hermite arrays) of each cell vertex, by vertex id (face and edge vertices have no entry) </summary>
        internal bool RecordVertexCrossings;
        internal List<int[]> VertexCrossings;
        internal Vector3d[] HermitePoints { get { return genPoints; } }
        internal Vector3d[] HermiteNormals { get { return genNormals; } }
        internal Vector3i VertexCellMin(int vid) { return genCell[vid].Min; }

        // split along the diagonal whose two triangles have the more similar normals; if that split
        // is rejected (would create a non-manifold edge), try the other diagonal
        void add_non_manifold_cells(Dictionary<long, Vector3i> cells, Cell[] polyCells)
        {
            foreach (Cell c in polyCells) {
                Vector3i coarse = fdiv(c.Min, F);
                if (F == 1 || c.Coarse)
                    cells[node_key(coarse)] = coarse;
            }
        }

        /// <summary>
        /// Triangles of the last Generate() that lie, by construction, inside the envelope of their grid edge
        /// (C.C.L. Wang's convex/concave criterion, decided with exact orient3d predicates): quads of four
        /// single-patch cells of one size whose vertices are strictly inside their cells. Envelopes of different
        /// grid edges are disjoint, so these cannot intersect each other; only the other triangles (CheckedTriangles)
        /// are checked for self-intersections.
        /// </summary>
        public int CoveredTriangles;
        /// <summary> triangles the self-intersection check of the last Generate() started from (not covered; 0 if ResolveSelfIntersections is off) </summary>
        public int CheckedTriangles;
        /// <summary> quads split along the diagonal the envelope criterion requires (one concave envelope vertex) </summary>
        public int ForcedDiagonals;
        /// <summary>
        /// vertices inserted on grid edges (at the edge's surface point): quads with two concave envelope vertices
        /// (or an exactly coplanar test), split into four triangles that stay inside the envelope
        /// </summary>
        public int EdgeVertices;
        /// <summary>
        /// quads of the last Generate() whose split by normal agreement alone would have kept a degenerate triangle (area at most
        /// 1e-12 times its squared longest edge, eg three vertices on a crease line) and that were split along the other
        /// diagonal, which has none (#800). Quads with both splits degenerate keep the agreement's choice and are not counted;
        /// the forced diagonals of the envelope criterion (ForcedDiagonals) do not use this rule
        /// </summary>
        public int DegenerateSplitsAvoided;
        internal TriangleMarks coveredTriangles = new TriangleMarks();

        // a set of triangle ids, one bit each: nearly all triangles are covered, and a hash set of them took a good part of the time of joining the mesh (#3201)
        internal sealed class TriangleMarks : IEnumerable<int>
        {
            ulong[] bits = new ulong[64];
            public int Count { get; private set; }
            public void Add(int t)
            {
                int k = t >> 6;
                if (k >= bits.Length) Array.Resize(ref bits, Math.Max(k + 1, 2 * bits.Length));
                ulong bit = 1UL << (t & 63);
                if ((bits[k] & bit) != 0) return;
                bits[k] |= bit; Count++;
            }
            public void AdoptBits(ulong[] newBits, int count) { bits = newBits.Length > 0 ? newBits : new ulong[1]; Count = count; }
            public bool Contains(int t) { return (t >> 6) < bits.Length && (bits[t >> 6] & (1UL << (t & 63))) != 0; }
            public IEnumerator<int> GetEnumerator()
            {
                for (int k = 0; k < bits.Length; ++k)
                    for (int i = 0; bits[k] != 0 && i < 64; ++i)
                        if ((bits[k] & (1UL << i)) != 0) yield return 64 * k + i;
            }
            System.Collections.IEnumerator System.Collections.IEnumerable.GetEnumerator() { return GetEnumerator(); }
        }
        internal HashSet<int> edgeVertexIds = new HashSet<int>();

        const int EnvelopeNone = -2, EnvelopeAny = -1, EnvelopeEdgeVertex = 4;

        // EnvelopeNone: the criterion does not apply (multi-patch, refinement transition, degenerate, a vertex not
        // strictly in its cell); EnvelopeAny: both diagonals are covered; 0..3: only the diagonal through poly[k]
        // (in the counter-clockwise order) is; EnvelopeEdgeVertex: neither is, an edge vertex is needed
        int envelope_case(GridEdge e, int[] poly, Cell[] cells, List<int> vertexPatches, Vector3d[] v)
        {
            for (int q = 0; q < 4; ++q) {
                if (vertexPatches[poly[q]] != 1) return EnvelopeNone;
                for (int r = q + 1; r < 4; ++r)
                    if (poly[q] == poly[r]) return EnvelopeNone;
                Vector3d lo = node_pos(cells[q].Min), hi = node_pos(cells[q].Min + cell_size(cells[q]) * Vector3i.One);
                Vector3d p = Mesh.GetVertex(poly[q]);
                for (int k = 0; k < 3; ++k)
                    if (!(p[k] > lo[k] && p[k] < hi[k])) return EnvelopeNone;
            }
            for (int q = 0; q < 4; ++q) v[q] = Mesh.GetVertex(poly[q]);
            int concaveAt;
            bool onPlane;
            int concave = ConcaveEnvelopeVertices(v, node_pos(e.Start), node_pos(e.End(F)), out concaveAt, out onPlane);
            if (onPlane || concave >= 2) return EnvelopeEdgeVertex;
            return concave == 0 ? EnvelopeAny : concaveAt;
        }

        const int PlanPart = 512;                   // cells or polygons handed to a thread at once
        internal int PlanBatch = 1 << 16;           // (changed by tests only)
        internal int PlanLeast = 4096;              // with fewer crossings the polygons are worked out one by one (changed by tests only)
        // What is known of a polygon before any triangle is appended: the vertices of its cells do not move while the polygons are made. Dual: no face around the edge needs a vertex
        struct PolygonPlan
        {
            public bool Made, Dual, StartInside;
            public Index4i Poly;
            public int Envelope;
            public QuadSplit Split;
        }
        // (with one size of cells and stored node values only: nothing here writes)
        PolygonPlan plan_polygon(GridEdge e, CellCrossings[] quadrants, int at, List<int> vertexPatches, Cell[] cells, int[] poly, Vector3d[] corners)
        {
            var plan = new PolygonPlan() { Made = true, Poly = new Index4i(-1, -1, -1, -1) };
            for (int q = 0; q < 4; ++q) {
                if (quadrant_cell(e, q, out cells[q]) == false) return plan;
                poly[q] = quadrants[at + q].EdgeVertex[cell_edge_slot(cells[q], e, q)];
                plan.Poly[q] = poly[q];
                if (poly[q] < 0) return plan;
            }
            plan.StartInside = is_inside(node_value(e.Start));
            for (int q = 0; q < 4; ++q)
                if (face_may_need_vertex(e, plan.StartInside, cells[q], cells[(q + 1) % 4], poly[q], poly[(q + 1) % 4])) return plan;
            plan.Dual = true;
            plan.Envelope = envelope_case(e, poly, cells, vertexPatches, corners);
            if (plan.Envelope == EnvelopeNone || plan.Envelope == EnvelopeAny)
                plan.Split = plan.StartInside ? quad_split(poly[0], poly[1], poly[2], poly[3]) : quad_split(poly[0], poly[3], poly[2], poly[1]);
            return plan;
        }

        // appends the polygon (in output orientation) as triangles; covered ones are recorded. forcedAt is the
        // case from envelope_case, with the diagonal given by a vertex id when forced.
        bool emit_quad(GridEdge e, int ci, int envelope, int[] poly, Vector3d[] hpoints, List<Vector3d> vertexMass, List<Vector3d> vertexPlane,
            List<Cell> vertexCell, List<Vector3d> vertexLast, List<int> vertexPatches, Cell cell, QuadSplit split)
        {
            if (envelope == EnvelopeNone)
                return append_quad(poly[0], poly[1], poly[2], poly[3], split);
            int before = Mesh.MaxTriangleID;
            if (envelope == EnvelopeAny) {
                if (append_quad(poly[0], poly[1], poly[2], poly[3], split) == false)
                    return false;
                mark_covered(before);
                return true;
            }
            if (envelope != EnvelopeEdgeVertex) {
                // the vertex the diagonal must pass through (by id: the orientation swap kept the diagonals)
                int j = Array.IndexOf(poly, forcedVertex);
                if (try_split(poly[j], poly[(j + 1) % 4], poly[(j + 2) % 4], poly[(j + 3) % 4])) {
                    mark_covered(before);
                    ForcedDiagonals++;
                    return true;
                }
            }
            // edge vertex: on the grid edge (the coordinates across the edge are the nodes', so it is exactly on
            // the segment), at the surface point along it, strictly between the end nodes
            Vector3d ve;
            if (edge_point(e, edge_surface_t(e, hpoints[ci], genNormals != null ? genNormals[ci] : Vector3d.Zero), out ve) == false)
                return append_quad(poly[0], poly[1], poly[2], poly[3], split);   // (the edge is too short to split in double)
            int vid = Mesh.AppendVertex(ve);
            if (certificate != null) certificate.EdgeVertex(vid, e);
            // (per-vertex lists are indexed by vertex id; a rolled back edge vertex can leave its id free for reuse)
            while (vertexMass.Count <= vid) {
                vertexMass.Add(ve); vertexPlane.Add(Vector3d.Zero); vertexCell.Add(cell); vertexLast.Add(ve); vertexPatches.Add(0);
            }
            vertexMass[vid] = ve; vertexPlane[vid] = Vector3d.Zero; vertexCell[vid] = cell; vertexLast[vid] = ve; vertexPatches[vid] = 0;
            int[] tris = new int[4];
            for (int i = 0; i < 4; ++i) {
                tris[i] = Mesh.AppendTriangle(poly[i], poly[(i + 1) % 4], vid);
                if (tris[i] < 0) {
                    for (int k = 0; k < i; ++k) Mesh.RemoveTriangle(tris[k], false, false);
                    Mesh.RemoveVertex(vid, false, false);
                    return append_quad(poly[0], poly[1], poly[2], poly[3], split);
                }
            }
            mark_covered(before);
            EdgeVertices++;
            edgeVertexIds.Add(vid);
            return true;
        }
        int forcedVertex;

        // where along e (its axis coordinate) the surface crosses it: the edge line cut with the tangent plane of
        // the Hermite data (exact for a planar surface; the Hermite point can lie off the edge, eg projected onto
        // an input mesh), or the Hermite point's coordinate if the plane is nearly parallel to the edge
        double edge_surface_t(GridEdge e, Vector3d hp, Vector3d hn)
        {
            Vector3d a = node_pos(e.Start);
            if (Math.Abs(hn[e.Axis]) > 0.1 * hn.Length) {
                double t = a[e.Axis] + hn.Dot(hp - a) / hn[e.Axis];
                if (double.IsNaN(t) == false && double.IsInfinity(t) == false) return t;
            }
            return hp[e.Axis];
        }

        // a point on the grid edge e: the coordinates across it are the nodes' (exactly on the segment), along it t
        // clamped to the edge shrunk by the cell margin (the midpoint if t is not finite); false if that is not
        // strictly inside the edge
        bool edge_point(GridEdge e, double t, out Vector3d p)
        {
            Vector3d a = node_pos(e.Start), b = node_pos(e.End(F));
            p = a;
            double lo = a[e.Axis], hi = b[e.Axis];
            double margin = Math.Max(QEFCellMargin, 0.01) * (hi - lo);
            p[e.Axis] = double.IsNaN(t) || double.IsInfinity(t) ? 0.5 * (lo + hi) : MathUtil.Clamp(t, lo + margin, hi - margin);
            if (!(p[e.Axis] > lo && p[e.Axis] < hi))
                p[e.Axis] = 0.5 * (lo + hi);
            return p[e.Axis] > lo && p[e.Axis] < hi;
        }

        // ---- the topology certificate (docs/internal/design/CONTOURING_TOPOLOGY.md, Theorem 2) ----

        /// <summary>
        /// (WindingContouring's topology certificate) record during Generate what Theorem 2 needs of the contour: off by
        /// default, no effect on the result
        /// </summary>
        internal bool RecordCertificateData;
        CertificateRecord certificate;

        /// <summary> what a recorded run was: its grid and its inside rule, as they were when the mesh was made </summary>
        internal struct CertificateRunInfo
        {
            /// <summary> a dense grid (no CandidateCells, hence no refinement: one cell size) </summary>
            public bool Dense;
            public double IsoValue;
            public bool InsideIsLess;
            /// <summary> node n is at Origin + CellSize * n (CellSize is the fine cell size) </summary>
            public Vector3d Origin;
            public double CellSize;
            /// <summary> nodes per axis of a dense grid; zero for a sparse run </summary>
            public Vector3i Corners;
        }
        /// <summary>
        /// Set when a Generate with RecordCertificateData has run through the mesh side of the certificate, null
        /// otherwise (no run yet, a run without the record, a cancelled run, or FindCrossings called again since; a
        /// simplified run happens only on an instance without the record and without samples, where this is null
        /// already): a certificate that reads this contour later checks it, and that the public fields still say
        /// what they said then.
        /// </summary>
        internal CertificateRunInfo? CertificateRun;
        /// test seam (the thread that calls Generate): true makes the face vertex asked for fail (as if none could be placed)
        [ThreadStatic] internal static Func<bool> FailFaceVertexForTests;
        /// (tests) the mesh side of the certificate again, on the mesh as it is now (eg after a test moved a vertex)
        internal void CheckCertificateMeshSideForTests() { if (certificate != null) certificate.Finish(this); }

        /// <summary>
        /// The mesh side of the certificate after Generate (RecordCertificateData): the cells where the contour is not
        /// known to be what Theorem 2 proves, as (min node, size): around a polygon of a kind the proof does not cover (at a
        /// refinement transition without face vertices, fact (ii); a face vertex that could not be placed, where facts (i)
        /// and (iii) fail; a fan without its edge vertex; a polygon left out of the grid), and around a face vertex outside
        /// its face (H1). And whether the whole contour
        /// fails: a vertex not strictly inside its cell or edge (H1), a triangle of no area or a left-out polygon (H2),
        /// self-intersections (H3), transition errors.
        /// </summary>
        internal bool CertificateMeshFails { get { return CertificateMeshFailures != MeshFailures.None; } }
        /// <summary> why the whole contour fails the mesh side (flags) </summary>
        [Flags] internal enum MeshFailures { None = 0, VertexPlacement = 1, NoArea = 2, LeftOut = 4, SelfIntersections = 8, Transitions = 16 }
        internal MeshFailures CertificateMeshFailures;
        internal List<KeyValuePair<Vector3i, int>> CertificateMeshCells = new List<KeyValuePair<Vector3i, int>>();

        /// <summary> the cells of the last Generate (min node in fine units, size in nodes), sorted </summary>
        internal List<KeyValuePair<Vector3i, int>> ContourCells()
        {
            var list = new List<KeyValuePair<Vector3i, int>>(lastCellList.Length);
            foreach (Cell c in lastCellList)
                list.Add(new KeyValuePair<Vector3i, int>(c.Min, cell_size(c)));
            return list;
        }
        Cell[] lastCellList = new Cell[0];

        /// <summary> (tests) the cell vertices (one per patch) of the last Generate's mesh, per cell (min node, size in nodes) </summary>
        internal Dictionary<(Vector3i, int), int> CellVertexCountsForTests()
        {
            var d = new Dictionary<(Vector3i, int), int>();
            foreach (int v in Mesh.VertexIndices()) {
                if (genPatches[v] < 1) continue;
                var key = (genCell[v].Min, cell_size(genCell[v]));
                int c;
                d.TryGetValue(key, out c);
                d[key] = c + 1;
            }
            return d;
        }

        /// <summary> (tests) the size (in fine nodes) of the cell of a vertex of the last Generate's mesh </summary>
        internal int VertexCellSize(int vid) { return cell_size(genCell[vid]); }
        internal int VertexPatchCountForTests(int vid) { return genPatches[vid]; }
        internal Vector3d VertexLastResortForTests(int vid) { return genLast[vid]; }
        internal bool VertexCellIsCoarseForTests(int vid) { return genCell[vid].Coarse; }
        internal Vector3d GridOriginForTests { get { return origin; } }
        internal double FineCellSizeForTests { get { return h; } }

        /// <summary> (tests) the number of crossed grid edges of the last Generate </summary>
        internal int CrossingCount { get { return crossings == null ? 0 : crossings.Count; } }

        /// <summary> is the coarse cell (coarse grid coordinates) refined (SetRefinement) </summary>
        internal bool IsRefinedCell(Vector3i coarseCell) { return is_refined(coarseCell); }

        /// <summary> the two-level grid of the last Generate, its pattern and its face rule, for the certificate </summary>
        internal CertificateGrid ContourGrid() { return new ContourCertificateGrid(this); }

        sealed class ContourCertificateGrid : CertificateGrid
        {
            readonly DualContouring dc;
            public ContourCertificateGrid(DualContouring dc) { this.dc = dc; }
            public override double Coord(int axis, int i) { return dc.origin[axis] + dc.h * i; }
            public override int BinSize { get { return dc.F; } }
            public override void CellFaces(Vector3i min, int size, List<GridFace> faces)
            {
                int F = dc.F;
                for (int a = 0; a < 3; ++a)
                    for (int side = 0; side < 2; ++side) {
                        Vector3i fmin = min; fmin[a] += side * size;
                        bool split = false;
                        if (size == F && F > 1) {
                            // a coarse cell's side next to a refined cell: the fine faces it is made of
                            Vector3i nb = fdiv(min, F); nb[a] += side == 0 ? -1 : 1;
                            split = dc.is_refined(nb);
                        }
                        if (!split) { faces.Add(new GridFace(fmin, a, size)); continue; }
                        int u = (a + 1) % 3, v = (a + 2) % 3;
                        for (int j = 0; j < F; ++j)
                            for (int i = 0; i < F; ++i)
                                faces.Add(new GridFace(fmin + axis_vec(u, i) + axis_vec(v, j), a, 1));
                    }
            }
            public override void FaceEdges(GridFace f, List<GridSegment> edges)
            {
                int F = dc.F;
                for (int k = 0; k < 4; ++k) {
                    Vector3i c0 = f.Corner(k), c1 = f.Corner((k + 1) % 4), d = c1 - c0;
                    int axis = d.x != 0 ? 0 : d.y != 0 ? 1 : 2;
                    Vector3i start = d[axis] > 0 ? c0 : c1;
                    // a coarse face's side next to a refined cell: the fine edges it is made of (as cell_edges)
                    if (f.Size == F && F > 1 && dc.is_subdivided_edge(fdiv(start, F), axis))
                        for (int t = 0; t < F; ++t) edges.Add(new GridSegment(start + axis_vec(axis, t), axis, 1));
                    else
                        edges.Add(new GridSegment(start, axis, f.Size));
                }
            }
            public override bool Crossed(GridSegment e)
            {
                return dc.crossingIndex.ContainsKey(dc.edge_key(new GridEdge(e.Start, e.Axis, e.Length == dc.F)));
            }
            public override bool NodeInside(Vector3i n) { return dc.is_inside(dc.node_value(n)); }
        }

        sealed class CertificateRecord
        {
            public readonly HashSet<long> Refused = new HashSet<long>(EdgeKeyComparer.Instance);
            public readonly Dictionary<long, Cell> RefusedCells = new Dictionary<long, Cell>(EdgeKeyComparer.Instance);
            // per face vertex its face, per edge vertex its grid edge
            readonly Dictionary<int, FaceVertexRecord> faceVertices = new Dictionary<int, FaceVertexRecord>();
            readonly Dictionary<int, GridEdge> edgeVertices = new Dictionary<int, GridEdge>();
            class FaceVertexRecord { public Vector3i Min; public int Normal, Size; }

            public void Refuse(Cell c) { long k = cell_key(c); if (Refused.Add(k)) RefusedCells[k] = c; }
            // a vertex that breaks H1 moves every polygon of its cell's edges: the whole contour is refused
            public MeshFailures Fails;
            // the cells around the four edges of a face (every polygon that crosses the face is one of those edges')
            public void RefuseAroundFace(Vector3i fmin, int normal, int size, DualContouring dc)
            {
                GridFace f = new GridFace(fmin, normal, size);
                for (int k = 0; k < 4; ++k) {
                    Vector3i c0 = f.Corner(k), c1 = f.Corner((k + 1) % 4), d = c1 - c0;
                    int axis = d.x != 0 ? 0 : d.y != 0 ? 1 : 2;
                    GridEdge e = new GridEdge(d[axis] > 0 ? c0 : c1, axis, size == dc.F);
                    for (int q = 0; q < 4; ++q) { Cell c; if (dc.quadrant_cell(e, q, out c)) Refuse(c); }
                }
            }
            public void Refuse(Cell[] cells, DualContouring dc) { foreach (Cell c in cells) Refuse(c); }

            public void FaceVertex(int vid, Vector3i fmin, int normal, int size, Cell A, Cell B)
            {
                if (vid < 0) return;     // (no face vertex could be placed: the polygons that asked are refused in Fan)
                faceVertices[vid] = new FaceVertexRecord() { Min = fmin, Normal = normal, Size = size };
            }
            public void EdgeVertex(int vid, GridEdge e) { edgeVertices[vid] = e; }

            public void Fan(GridEdge e, int ci, List<int> cycle, Cell[] cells, bool onEdge, List<CycleFace> faces, DualContouring dc)
            {
                // a fan around its edge vertex (Theorem 2, face vertices). Facts (i) and (iii) hold by construction: every
                // polygon through a face asks face_vertex with the same two cells, whose decision (dual or a vertex) depends
                // only on the face and the cells' patch counts, and a face vertex is keyed by the face and its segment, so
                // the two polygons of a segment share it and no other polygon uses it. They fail where no face vertex could
                // be placed (refused here), and fact (ii) where a transition polygon got no face vertex at all (refused in
                // Generate: it is not a fan then). A fan
                // without its edge vertex (the edge too short in double) is not covered either.
                if (!onEdge) { Refuse(cells, dc); return; }
                // (a face between cells of two sizes always asks for a face vertex: face_vertex never calls it dual)
                foreach (CycleFace cf in faces)
                    if (cf.Vertex == FaceVertexFailed) { Refuse(cells, dc); return; }
            }

            public void Finish(DualContouring dc)
            {
                DMesh3 mesh = dc.Mesh;
                Fails = MeshFailures.None;
                // H1 for a face vertex: in the face's plane, strictly inside the face (else the cells around the face's edges,
                // whose polygons are the fans through it)
                foreach (var kv in faceVertices) {
                    FaceVertexRecord r = kv.Value;
                    if (!mesh.IsVertex(kv.Key)) continue;
                    Vector3d p = mesh.GetVertex(kv.Key);
                    int a1 = (r.Normal + 1) % 3, a2 = (r.Normal + 2) % 3;
                    Vector3d lo = dc.node_pos(r.Min), hi = dc.node_pos(r.Min + axis_vec(a1, r.Size) + axis_vec(a2, r.Size));
                    if (!(p[r.Normal] == lo[r.Normal] && p[a1] > lo[a1] && p[a1] < hi[a1] && p[a2] > lo[a2] && p[a2] < hi[a2]))
                        RefuseAroundFace(r.Min, r.Normal, r.Size, dc);
                }
                // H1 for an edge vertex: on its grid edge, strictly between the end nodes
                foreach (var kv in edgeVertices) {
                    if (!mesh.IsVertex(kv.Key)) continue;
                    GridEdge e = kv.Value;
                    Vector3d p = mesh.GetVertex(kv.Key), a = dc.node_pos(e.Start), b = dc.node_pos(e.End(dc.F));
                    int u = (e.Axis + 1) % 3, v = (e.Axis + 2) % 3;
                    if (!(p[u] == a[u] && p[v] == a[v] && p[e.Axis] > a[e.Axis] && p[e.Axis] < b[e.Axis])) Fails |= MeshFailures.VertexPlacement;
                }
                // H1 for a cell vertex: strictly inside its cell
                foreach (int v in mesh.VertexIndices()) {
                    if (dc.genPatches[v] < 1) continue;
                    if (!dc.strictly_in_cell(v, dc.genCell[v])) Fails |= MeshFailures.VertexPlacement;
                }
                // H2: no triangle of no area (refused at its cell vertices' cells)
                foreach (int t in mesh.TriangleIndices()) {
                    Index3i tv = mesh.GetTriangle(t);
                    var T = new Triangle3d(mesh.GetVertex(tv.a), mesh.GetVertex(tv.b), mesh.GetVertex(tv.c));
                    if (ExactTriangleIntersection.IsDegenerate(ref T)) Fails |= MeshFailures.NoArea;
                }
                // H2 (no polygon left out), H3 (no self-intersections), the transitions: of the whole contour
                if (dc.NonManifoldTriangles > 0) Fails |= MeshFailures.LeftOut;
                if (dc.TransitionErrors > 0) Fails |= MeshFailures.Transitions;
                if (!dc.SelfIntersectionFree) Fails |= MeshFailures.SelfIntersections;
                dc.CertificateMeshFailures = Fails;
                var keys = new List<long>(Refused);
                keys.Sort();
                dc.CertificateMeshCells = new List<KeyValuePair<Vector3i, int>>(keys.Count);
                foreach (long k in keys) dc.CertificateMeshCells.Add(new KeyValuePair<Vector3i, int>(RefusedCells[k].Min, dc.cell_size(RefusedCells[k])));
            }
        }

        // ---- face vertices (option B of docs/internal/design/DC_INTERSECTION_FREE.md) ----
        List<Vector3d> genMass, genPlane, genLast;
        List<Cell> genCell;
        internal List<int> genPatches;
        Dictionary<EdgeKey, int> builtCrossingIndex;
        // built on the first use: only face vertices (and the certificate) ask for a crossing by its edge
        // (the certificate asks from parallel loops: the table is filled before it is published)
        Dictionary<EdgeKey, int> crossingIndex {
            get {
                Dictionary<EdgeKey, int> index = System.Threading.Volatile.Read(ref builtCrossingIndex);
                if (index == null) {
                    index = new Dictionary<EdgeKey, int>(crossings.Count);
                    for (int c = 0; c < crossings.Count; ++c) index[edge_key(crossings[c])] = c;
                    index = System.Threading.Interlocked.CompareExchange(ref builtCrossingIndex, index, null) ?? index;
                }
                return index;
            }
        }
        Vector3d[] genPoints, genNormals;
        // per (face, segment): the face vertex, or -1 if none could be placed (the face then stays dual)
        Dictionary<EdgeKey, int> faceVertices = new Dictionary<EdgeKey, int>();
        /// <summary>
        /// face vertices of the last Generate(): on faces between cells of different size (refinement transitions)
        /// and on ambiguous faces between two single-patch cells, where the dual quads would leave out a
        /// non-manifold quad. With an edge vertex on the grid edge, their polygons become fans whose triangles stay
        /// inside one cell each (Ju and Udeshi 2006)
        /// </summary>
        public int FaceVertices;
        /// <summary>
        /// face vertices not placed at the in-face QEF point of their segment (it was outside the region that keeps
        /// the fans of the face apart, or the Hermite data was missing): the sharpness there is not kept
        /// </summary>
        public int ClampedFaceVertices;

        internal HashSet<int> faceVertexIds = new HashSet<int>();
        /// test seam (the thread that calls Generate): skip the self-intersection repair, for tests that need a
        /// contour that still intersects (eg the not-clean paths of MeshRobustRepair)
        [ThreadStatic] internal static bool SkipResolveForTests;

        int append_aux_vertex(Vector3d p, Cell cell)
        {
            int vid = Mesh.AppendVertex(p);
            while (genMass.Count <= vid) {
                genMass.Add(p); genPlane.Add(Vector3d.Zero); genCell.Add(cell); genLast.Add(p); genPatches.Add(0);
            }
            genMass[vid] = p; genPlane[vid] = Vector3d.Zero; genCell[vid] = cell; genLast[vid] = p; genPatches[vid] = 0;
            return vid;
        }

        // the face between the consecutive cells A and B around e: the face of the smaller cell (it lies in the
        // other's face), as its min corner, normal axis and size
        bool shared_face(Cell A, Cell B, GridEdge e, out Vector3i fmin, out int normal, out int fsize)
        {
            int sa = cell_size(A), sb = cell_size(B);
            Cell small = sa <= sb ? A : B;
            fsize = Math.Min(sa, sb);
            fmin = small.Min;
            normal = -1;
            for (int k = 0; k < 3; ++k) {
                if (k == e.Axis) continue;
                if (A.Min[k] + sa == B.Min[k]) { normal = k; fmin[k] = B.Min[k]; break; }
                if (B.Min[k] + sb == A.Min[k]) { normal = k; fmin[k] = A.Min[k]; break; }
            }
            return normal >= 0;
        }

        // the cycle of vertices around e (counter-clockwise around +axis): the cell vertices, each once, with the
        // face vertex between two cells where their face needs one. null if no face needs one (a plain dual
        // polygon). covered: every cell vertex has one patch and is strictly inside its cell, so each fan triangle
        // lies in its tetrahedron (cell vertex, face point, e) inside one cell (or Wang's (v_p, v_q, e) for a
        // dual face)
        List<int> polygon_cycle(GridEdge e, int[] poly, Cell[] cells, out bool covered)
        {
            covered = true;
            lastCycleFailed = false;
            // fast path (no allocation): most polygons need no face vertex
            bool any = false, startInside = is_inside(node_value(e.Start));
            for (int q = 0; q < 4 && !any; ++q) {
                Cell A = cells[q], B = cells[(q + 1) % 4];
                if (cell_key(A) != cell_key(B) && face_may_need_vertex(e, startInside, A, B, poly[q], poly[(q + 1) % 4]))
                    any = true;
            }
            if (!any)
                return null;
            // the distinct cells around e in order (a coarse cell can fill two neighbouring quadrants)
            var cq = new List<int>(4);
            for (int q = 0; q < 4; ++q)
                if (cq.Count == 0 || cell_key(cells[cq[cq.Count - 1]]) != cell_key(cells[q]))
                    cq.Add(q);
            if (cq.Count > 1 && cell_key(cells[cq[cq.Count - 1]]) == cell_key(cells[cq[0]]))
                cq.RemoveAt(cq.Count - 1);
            if (cq.Count < 2)
                return null;
            var cycle = new List<int>(8);
            bool anyFace = false;
            lastCycleFaces.Clear();
            for (int i = 0; i < cq.Count; ++i) {
                int qa = cq[i], qb = cq[(i + 1) % cq.Count];
                cycle.Add(poly[qa]);
                if (genPatches[poly[qa]] != 1 || strictly_in_cell(poly[qa], cells[qa]) == false) covered = false;
                int fv = face_vertex(e, cells[qa], cells[qb], poly[qa], poly[qb]);
                if (fv >= 0) { cycle.Add(fv); anyFace = true; }
                else if (fv == FaceVertexFailed) { covered = false; lastCycleFailed = true; }
                lastCycleFaces.Add(new CycleFace() { A = cells[qa], B = cells[qb], Vertex = fv });
            }
            return anyFace ? cycle : null;
        }
        const int FaceDual = -1, FaceVertexFailed = -2;
        // the faces between consecutive cells of the last polygon_cycle, and whether the last emit_fan had its edge vertex
        struct CycleFace { public Cell A, B; public int Vertex; }
        readonly List<CycleFace> lastCycleFaces = new List<CycleFace>();
        bool lastFanOnEdge, lastCycleFailed;

        // the crossing on the grid edge between two face corners: the edge itself, or one of its fine sub-edges
        // (a coarse edge subdivided between refined and unrefined cells)
        bool face_edge_crossing(Vector3i c0, Vector3i c1, out int ci)
        {
            Vector3i d = c1 - c0;
            int axis = d.x != 0 ? 0 : d.y != 0 ? 1 : 2;
            Vector3i start = d[axis] > 0 ? c0 : c1;
            int len = Math.Abs(d[axis]);
            if (len == F && F > 1 && crossingIndex.TryGetValue(edge_key(new GridEdge(start, axis, true)), out ci)) return true;
            for (int k = 0; k < len; ++k)
                if (crossingIndex.TryGetValue(edge_key(new GridEdge(start + axis_vec(axis, k), axis, false)), out ci)) return true;
            ci = -1;
            return false;
        }
        // is the grid node n on the axis-parallel segment from a to b
        static bool on_segment(Vector3i n, Vector3i a, Vector3i b)
        {
            for (int k = 0; k < 3; ++k)
                if (n[k] < Math.Min(a[k], b[k]) || n[k] > Math.Max(a[k], b[k])) return false;
            return true;
        }

        // false if the face between A and B around e is certainly dual (the same size, and a multi-patch cell or
        // not ambiguous); e's end nodes have different signs, so the face is ambiguous only if the two corners
        // across it continue the alternation
        bool face_may_need_vertex(GridEdge e, bool startInside, Cell A, Cell B, int vA, int vB)
        {
            int sa = cell_size(A), sb = cell_size(B);
            if (sa != sb) return true;
            if (genPatches[vA] != 1 || genPatches[vB] != 1) return false;
            if ((e.Coarse ? F : 1) != sa) return true;     // a fine edge on a coarse face: the full test
            // the in-plane axis across the face from e: the one along which A and B are not separated
            int w = -1;
            for (int k = 0; k < 3; ++k) {
                if (k == e.Axis) continue;
                if (A.Min[k] == B.Min[k]) { w = k; break; }
            }
            if (w < 0) return true;
            int d = (A.Min[w] < e.Start[w]) ? -sa : sa;
            Vector3i s0 = e.Start, s1 = e.End(F), t1 = s1, t0 = s0;
            t1[w] += d; t0[w] += d;
            // (a node value is a search in a table for a sparse grid, so no more of them than it takes)
            bool i0 = startInside, i1 = !startInside;
            return is_inside(node_value(t1)) == i0 && is_inside(node_value(t0)) == i1;
        }

        bool strictly_in_cell(int vid, Cell c)
        {
            Vector3d lo = node_pos(c.Min), hi = node_pos(c.Min + cell_size(c) * Vector3i.One);
            Vector3d p = Mesh.GetVertex(vid);
            for (int k = 0; k < 3; ++k)
                if (!(p[k] > lo[k] && p[k] < hi[k])) return false;
            return true;
        }

        // the face vertex of the segment of e on the face between A and B, or -1 if the face is dual (two cells
        // of one size with one patch each, a face that is not ambiguous) or no face vertex could be placed
        int face_vertex(GridEdge e, Cell A, Cell B, int vA, int vB)
        {
            Vector3i fmin; int normal, fsize;
            if (shared_face(A, B, e, out fmin, out normal, out fsize) == false)
                return FaceVertexFailed;
            int a1 = (normal + 1) % 3, a2 = (normal + 2) % 3;
            Vector3i[] corner = { fmin, fmin + axis_vec(a1, fsize), fmin + axis_vec(a1, fsize) + axis_vec(a2, fsize), fmin + axis_vec(a2, fsize) };
            bool[] inside = new bool[4];
            int changes = 0;
            for (int i = 0; i < 4; ++i) inside[i] = is_inside(node_value(corner[i]));
            for (int i = 0; i < 4; ++i) if (inside[i] != inside[(i + 1) % 4]) changes++;
            bool ambiguous = changes == 4;
            // a face vertex where the dual polygons cannot stay manifold (an ambiguous face between two single-patch
            // cells: both segments would join the same two vertices) or cannot be covered (cells of different
            // size). Not next to multi-patch cells: they already have a vertex per segment, and face vertices
            // there cost sharpness (the in-face QEF point is often outside the allowed region) for no guarantee,
            // since the fans of different patches in one cell are checked anyway
            bool singleA = genPatches[vA] == 1, singleB = genPatches[vB] == 1;
            bool dual = cell_size(A) == cell_size(B) && (!ambiguous || !(singleA && singleB));
            if (dual)
                return FaceDual;
            // the segment of e: on an ambiguous face, each segment cuts off one inside corner (the face rule of
            // cell_patches: inside corners stay apart), the one at e's inside end
            int seg = 0;
            if (ambiguous) {
                // e is on the face edge from corner i to i+1 (a fine edge on a subdivided coarse face edge, whose
                // signs are equivalent to the coarse ones, or the face edge itself): the segment is the one
                // around that face edge's inside corner
                seg = -1;
                for (int i = 0; i < 4 && seg < 0; ++i) {
                    int j = (i + 1) % 4;
                    if (on_segment(e.Start, corner[i], corner[j]) && on_segment(e.End(F), corner[i], corner[j]))
                        seg = inside[i] ? i : inside[j] ? j : -1;
                }
                if (seg < 0) return FaceVertexFailed;
            }
            EdgeKey key = new EdgeKey() { Node = node_key(fmin), Code = (normal * 2 + (fsize > 1 ? 1 : 0)) * 8 + seg };
            int vid;
            if (faceVertices.TryGetValue(key, out vid))
                return vid;
            Vector3d p;
            bool atQef = false;
            vid = (FailFaceVertexForTests == null || !FailFaceVertexForTests())
                && place_face_vertex(corner, inside, normal, ambiguous, seg, Mesh.GetVertex(vA), Mesh.GetVertex(vB), out p, out atQef)
                ? append_aux_vertex(p, A) : FaceVertexFailed;
            if (vid >= 0) { FaceVertices++; faceVertexIds.Add(vid); if (!atQef) ClampedFaceVertices++; }
            if (certificate != null) certificate.FaceVertex(vid, fmin, normal, fsize, A, B);
            faceVertices[key] = vid;
            return vid;
        }

        // strictly inside the face, and on an ambiguous face strictly on the side of its segment's corner of the
        // diagonal through the two neighbouring corners, so the fans of the two segments are disjoint: the point
        // where the segment pA-pB crosses the face (as dual contouring would place it) if that is allowed, else the
        // midpoint of the segment's two edge points, else the centroid of the allowed triangle / the face center
        bool place_face_vertex(Vector3i[] corner, bool[] inside, int normal, bool ambiguous, int seg, Vector3d pA, Vector3d pB, out Vector3d p, out bool atQef)
        {
            atQef = false;
            int a1 = (normal + 1) % 3, a2 = (normal + 2) % 3;
            Vector3d[] c = new Vector3d[4];
            for (int i = 0; i < 4; ++i) c[i] = node_pos(corner[i]);
            double plane = c[0][normal];
            Func<Vector3d, bool> allowed = (x) => {
                if (!(x[a1] > c[0][a1] && x[a1] < c[2][a1] && x[a2] > c[0][a2] && x[a2] < c[2][a2])) return false;
                if (!ambiguous) return true;
                Vector3d b = c[(seg + 1) % 4], d = c[(seg + 3) % 4];
                // ExactPredicates checks the range of AdaptivePredicates (Expansion.InRange) and falls back to the exact
                // integer kernels outside it, so the sign is right for every finite coordinate (issue #1589)
                Vector2d vb = new Vector2d(b[a1], b[a2]), vd = new Vector2d(d[a1], d[a2]);
                int sx = ExactPredicates.Orient2d(vb, vd, new Vector2d(x[a1], x[a2]));
                int sc = ExactPredicates.Orient2d(vb, vd, new Vector2d(c[seg][a1], c[seg][a2]));
                return sx != 0 && sx == sc;
            };
            // the segment's edges: around the corner seg (ambiguous), else the two edges with a sign change
            var segEdges = new List<int>(2);
            for (int i = 0; i < 4; ++i) {
                int j = (i + 1) % 4;
                if (inside[i] == inside[j]) continue;
                if (ambiguous && i != seg && j != seg) continue;
                segEdges.Add(i);
            }
            // 1. dual contouring in the face: the point of the face plane closest (least squares) to the tangent
            // lines of the Hermite data of the segment's edges, projected into the plane (on the surface at a
            // crease through the face)
            {
                var pts2 = new List<Vector2d>(2); var nrm2 = new List<Vector2d>(2);
                foreach (int i in segEdges) {
                    int ci;
                    if (face_edge_crossing(corner[i], corner[(i + 1) % 4], out ci) == false) continue;
                    Vector3d hp = genPoints[ci], hn = genNormals[ci];
                    Vector2d n2 = new Vector2d(hn[a1], hn[a2]);
                    if (n2.Length < 1e-6) continue;
                    pts2.Add(new Vector2d(hp[a1], hp[a2])); nrm2.Add(n2.Normalized);
                }
                if (pts2.Count == 2) {
                    Vector2d m = 0.5 * (pts2[0] + pts2[1]);
                    double det = nrm2[0].x * nrm2[1].y - nrm2[0].y * nrm2[1].x;
                    Vector2d x = m;
                    if (Math.Abs(det) > 0.1) {
                        // the two tangent lines meet: n_k . x = n_k . p_k
                        double r0 = nrm2[0].Dot(pts2[0] - m), r1 = nrm2[1].Dot(pts2[1] - m);
                        x = m + new Vector2d((r0 * nrm2[1].y - r1 * nrm2[0].y) / det, (nrm2[0].x * r1 - nrm2[1].x * r0) / det);
                    } else {
                        // nearly parallel: the mean line through the mass point
                        Vector2d n = (nrm2[0].Dot(nrm2[1]) >= 0 ? nrm2[0] + nrm2[1] : nrm2[0] - nrm2[1]).Normalized;
                        x = m + (0.5 * (n.Dot(pts2[0] - m) + n.Dot(pts2[1] - m))) * n;
                    }
                    p = Vector3d.Zero;
                    p[normal] = plane; p[a1] = x.x; p[a2] = x.y;
                    if (allowed(p)) { atQef = true; return true; }
                    // the QEF point clamped into the face (shrunk by the cell margin); if that is still not
                    // allowed, the allowed point closest to it on the way to the mass point of the segment's
                    // surface points (bisection), so the vertex stays near the crease
                    Vector3d mp = Vector3d.Zero;
                    mp[normal] = plane; mp[a1] = m.x; mp[a2] = m.y;
                    double m1 = Math.Max(QEFCellMargin, 0.01) * (c[2][a1] - c[0][a1]), m2 = Math.Max(QEFCellMargin, 0.01) * (c[2][a2] - c[0][a2]);
                    Vector3d q = p;
                    q[a1] = MathUtil.Clamp(q[a1], c[0][a1] + m1, c[2][a1] - m1);
                    q[a2] = MathUtil.Clamp(q[a2], c[0][a2] + m2, c[2][a2] - m2);
                    if (allowed(q)) { p = q; return true; }
                    // on an ambiguous face: the QEF minimum on the diagonal that bounds the allowed triangle, moved
                    // into it by the cell margin (the constrained minimum lies on that boundary for a convex QEF)
                    if (ambiguous) {
                        Vector2d cs = new Vector2d(c[seg][a1], c[seg][a2]);
                        Vector2d b2 = new Vector2d(c[(seg + 1) % 4][a1], c[(seg + 1) % 4][a2]), d2 = new Vector2d(c[(seg + 3) % 4][a1], c[(seg + 3) % 4][a2]);
                        double w = Math.Max(QEFCellMargin, 0.01);
                        Vector2d P0 = b2 + w * (cs - 0.5 * (b2 + d2)), D = d2 - b2;
                        double num = 0, den = 0;
                        for (int k = 0; k < 2; ++k) {
                            double nd = nrm2[k].Dot(D);
                            num += nd * nrm2[k].Dot(P0 - pts2[k]);
                            den += nd * nd;
                        }
                        double t = den > 1e-20 * D.LengthSquared ? MathUtil.Clamp(-num / den, w, 1 - w) : 0.5;
                        Vector2d y = P0 + t * D;
                        Vector3d r = Vector3d.Zero;
                        r[normal] = plane; r[a1] = y.x; r[a2] = y.y;
                        if (allowed(r)) { p = r; return true; }
                    }
                    if (allowed(mp)) {
                        double lo = 0, hi = 1;   // q + t (mp - q): t = hi is allowed
                        for (int it = 0; it < 30; ++it) {
                            double mid = 0.5 * (lo + hi);
                            Vector3d r = Vector3d.Lerp(q, mp, mid);
                            r[normal] = plane;
                            if (allowed(r)) hi = mid; else lo = mid;
                        }
                        p = Vector3d.Lerp(q, mp, hi);
                        p[normal] = plane;
                        if (allowed(p)) return true;
                        p = mp;
                        return true;
                    }
                }
            }
            double da = pA[normal] - plane, db = pB[normal] - plane;
            if ((da < 0 && db > 0) || (da > 0 && db < 0)) {
                double t = da / (da - db);
                p = pA + t * (pB - pA);
                p[normal] = plane;
                if (allowed(p)) return true;
            }
            var pts = new List<Vector3d>(2);
            foreach (int i in segEdges) {
                int j = (i + 1) % 4;
                double fi = unpropagated_node_value(corner[i]), fj = unpropagated_node_value(corner[j]);
                double t = values_differ(fi, fj) ? MathUtil.Clamp((IsoValue - fi) / (fj - fi), 0.25, 0.75) : 0.5;
                pts.Add(Vector3d.Lerp(c[i], c[j], t));
            }
            if (pts.Count == 2) {
                p = 0.5 * (pts[0] + pts[1]);
                p[normal] = plane;
                if (allowed(p)) return true;
            }
            p = ambiguous ? (c[seg] + c[(seg + 1) % 4] + c[(seg + 3) % 4]) / 3 : 0.25 * (c[0] + c[1] + c[2] + c[3]);
            p[normal] = plane;
            return allowed(p);
        }

        // the cycle as a fan around an edge vertex on e (in output orientation); covered if the cycle is
        bool emit_fan(GridEdge e, int ci, List<int> cycle, bool covered, Vector3d[] hpoints, Cell cell)
        {
            if (is_inside(node_value(e.Start)) == false)
                cycle.Reverse();
            int before = Mesh.MaxTriangleID;
            Vector3d ve;
            int n = cycle.Count;
            var tris = new List<int>(n);
            int center;
            bool onEdge = edge_point(e, edge_surface_t(e, hpoints[ci], genNormals != null ? genNormals[ci] : Vector3d.Zero), out ve);
            lastFanOnEdge = onEdge;
            if (onEdge) {
                center = append_aux_vertex(ve, cell);
                if (certificate != null) certificate.EdgeVertex(center, e);
                for (int i = 0; i < n; ++i) {
                    int t = Mesh.AppendTriangle(cycle[i], cycle[(i + 1) % n], center);
                    if (t < 0) {
                        foreach (int r in tris) Mesh.RemoveTriangle(r, false, false);
                        Mesh.RemoveVertex(center, false, false);
                        NonManifoldTriangles += n;
                        return false;
                    }
                    tris.Add(t);
                }
                EdgeVertices++;
                edgeVertexIds.Add(center);
                if (covered) mark_covered(before);
                return true;
            }
            // (the edge too short to split in double) a fan from the first vertex, not covered
            for (int i = 1; i + 1 < n; ++i) {
                int t = Mesh.AppendTriangle(cycle[0], cycle[i], cycle[i + 1]);
                if (t < 0) {
                    foreach (int r in tris) Mesh.RemoveTriangle(r, false, false);
                    NonManifoldTriangles += n - 2;
                    return false;
                }
                tris.Add(t);
            }
            return true;
        }

        void mark_covered(int fromTid)
        {
            for (int t = fromTid; t < Mesh.MaxTriangleID; ++t)
                if (Mesh.IsTriangle(t)) coveredTriangles.Add(t);
        }

        // which diagonal a quad is split along, if it is worked out (Made)
        struct QuadSplit { public bool Made, PreferA, ByAgreement; }
        QuadSplit quad_split(int v0, int v1, int v2, int v3)
        {
            Vector3d p0 = Mesh.GetVertex(v0), p1 = Mesh.GetVertex(v1), p2 = Mesh.GetVertex(v2), p3 = Mesh.GetVertex(v3);
            // the diagonal whose two triangles' normals agree best; a split with a degenerate triangle (eg three vertices on a
            // crease line, #800) loses against one without: its normal is rounding noise, and the triangle has no area. With both
            // splits degenerate (or neither) the agreement decides, as before
            bool degA = degenerate(p0, p1, p2) || degenerate(p0, p2, p3) || below_floor(p0, p1, p2) || below_floor(p0, p2, p3),
                degB = degenerate(p1, p2, p3) || degenerate(p1, p3, p0) || below_floor(p1, p2, p3) || below_floor(p1, p3, p0);
            // (ExactHermite = false keeps its output from before 2026-11: edge vectors below 2.2e-16 are zero)
            double splitA = ExactHermite ? triangle_normal(p0, p1, p2).Dot(triangle_normal(p0, p2, p3)) : triangle_normal_before(p0, p1, p2).Dot(triangle_normal_before(p0, p2, p3));
            double splitB = ExactHermite ? triangle_normal(p1, p2, p3).Dot(triangle_normal(p1, p3, p0)) : triangle_normal_before(p1, p2, p3).Dot(triangle_normal_before(p1, p3, p0));
            bool byAgreement = splitA >= splitB;
            bool preferA = (degA != degB) ? degB : byAgreement;
            return new QuadSplit() { Made = true, PreferA = preferA, ByAgreement = byAgreement };
        }

        bool append_quad(int v0, int v1, int v2, int v3, QuadSplit split)
        {
            if (!split.Made) split = quad_split(v0, v1, v2, v3);
            bool preferA = split.PreferA, byAgreement = split.ByAgreement;
            if (try_split(preferA ? v0 : v1, preferA ? v1 : v2, preferA ? v2 : v3, preferA ? v3 : v0)) {
                if (preferA != byAgreement) DegenerateSplitsAvoided++;   // the rule changed the choice, and that split was taken
                return true;
            }
            if (try_split(preferA ? v1 : v0, preferA ? v2 : v1, preferA ? v3 : v2, preferA ? v0 : v3))
                return true;
            NonManifoldTriangles += 2;
            return false;
        }
        /// <summary>
        /// (internal, default 0 = off: the output of every other caller is unchanged) an absolute area: a triangle of a quad split below it counts as
        /// degenerate in the choice of the diagonal, like a split with three vertices on a line (the split without such a triangle is taken; with both
        /// splits degenerate, or neither, the agreement of the normals decides as before). The test above is relative to the triangle's own longest
        /// edge, so it takes a cell-sized sliver of aspect 1e-11 in a large box as fine, which a check relative to the box (MeshRobustRepair.NotCleanReason:
        /// area below 1e-12 of the squared box diagonal) calls degenerate; MeshOffset sets it to that threshold of its grid (#2211).
        /// </summary>
        internal double AreaFloor;
        /// <summary> sparse mode, for a part of a surface: the search goes on only into coarse cells where this holds (else along the whole connected surface); the vertices of the cells at the rim are not those of the whole </summary>
        internal Func<Vector3i, bool> SearchWithinF;
        bool below_floor(Vector3d a, Vector3d b, Vector3d c) { return BelowFloor(AreaFloor, a, b, c); }
        /// <summary> (tests) the triangle's area (half the length of the cross product) is below floor; floor 0 is off </summary>
        internal static bool BelowFloor(double floor, Vector3d a, Vector3d b, Vector3d c) { return floor > 0 && 0.5 * (b - a).Cross(c - a).Length < floor; }

        // area below 1e-12 times the squared longest edge (relative, so scale-free; the threshold of NotCleanReason, which is
        // relative to the bounding box, is coarser for every triangle smaller than the box)
        internal static bool degenerate(Vector3d a, Vector3d b, Vector3d c)
        {
            Vector3d ab = b - a, bc = c - b, ca = a - c;
            double lab = ab.LengthSquared, lbc = bc.LengthSquared, lca = ca.LengthSquared;
            Vector3d longest = lab >= lbc && lab >= lca ? ab : lbc >= lca ? bc : ca;
            return !cross_exceeds(ab, -ca, longest, 2e-12);
        }

        // |u x v| > factor * |r|^2, for vectors of any magnitude. The length of a cross product is a second power of the vectors, and the
        // comparison with |r|^2 a fourth power of their scale: it overflows to infinity above about 2^256 and underflows to zero below
        // about 2^-256 (a triangle of such edges was then never or always degenerate). Where |r|^2 is in 1e-100 .. 1e100 the squares
        // are the ones the unscaled test always took (same bits); otherwise the three vectors are scaled by the same power of two, which
        // is exact, and the comparison is the same one on numbers of order 1.
        internal static bool cross_exceeds(Vector3d u, Vector3d v, Vector3d r, double factor)
        {
            double r2 = r.LengthSquared;
            if (r2 > 1e-100 && r2 < 1e100)
                return u.Cross(v).Length > factor * r2;
            double m = Math.Max(Math.Max(Math.Abs(r.x), Math.Max(Math.Abs(r.y), Math.Abs(r.z))),
                Math.Max(Math.Max(Math.Abs(u.x), Math.Max(Math.Abs(u.y), Math.Abs(u.z))), Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)))));
            if (!(m > 0) || double.IsInfinity(m))
                return u.Cross(v).Length > factor * r2;
            int k = -exponent_of(m);
            Vector3d us = new Vector3d(ExactPoint3.ScaleB(u.x, k), ExactPoint3.ScaleB(u.y, k), ExactPoint3.ScaleB(u.z, k));
            Vector3d vs = new Vector3d(ExactPoint3.ScaleB(v.x, k), ExactPoint3.ScaleB(v.y, k), ExactPoint3.ScaleB(v.z, k));
            Vector3d rs = new Vector3d(ExactPoint3.ScaleB(r.x, k), ExactPoint3.ScaleB(r.y, k), ExactPoint3.ScaleB(r.z, k));
            return us.Cross(vs).Length > factor * rs.LengthSquared;
        }

        bool try_split(int a, int b, int c, int d)
        {
            int t0 = Mesh.AppendTriangle(a, b, c);
            if (t0 < 0)
                return false;
            int t1 = Mesh.AppendTriangle(a, c, d);
            if (t1 < 0) {
                Mesh.RemoveTriangle(t0, false, false);
                return false;
            }
            return true;
        }
    }
}
