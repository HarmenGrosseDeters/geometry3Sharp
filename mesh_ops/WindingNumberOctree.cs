// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;

namespace gs
{
    /// <summary>
    /// Adaptive octree over a mesh that finds the leaf cells the WindingIso surface of the mesh winding
    /// number can pass through, evaluating the winding number only at the corners of cells it subdivides.
    /// The work grows with the surface area (x4 per level) instead of the volume (x8 per level).
    ///
    /// A cell is subdivided if input triangles are near it, or if the winding number crosses WindingIso
    /// between its corners (this catches iso-surfaces spanning holes, away from the triangles).
    /// SurfaceCells are leaf cells in integer leaf-grid coordinates: cell (i,j,k) spans
    /// Origin + LeafCellSize * [i,i+1] x [j,j+1] x [k,k+1]. NodeValue() gives (cached) winding numbers at
    /// leaf-grid nodes, for use with DualContouring.CandidateCells / NodeValueF.
    ///
    /// For closed, consistently oriented input meshes, most node values are not evaluated but copied from a
    /// neighbour node: the winding number of such a mesh is an integer that only changes where the
    /// surface is crossed, so if no triangle touches the grid edge to the neighbour, the value is the same.
    /// With open borders (holes, cracks) or inconsistent orientation (edges whose two triangles run along
    /// them in the same direction act like borders) the winding number varies continuously. When
    /// FastWindingNumber dominates (large single-mesh inputs with moderate open-edge counts, FWNBeta >= 2.0,
    /// FWNApproxOrder == 2), node signs are propagated along triangle-free grid edges only while |w_cert - WindingIso|
    /// minus the FastWindingNumber order-3/order-4 remainder certificate and the cumulative Biot-Savart edge-step
    /// bound remains strictly positive; otherwise values are evaluated directly.
    /// Values that may be copied are computed from the winding numbers rounded to integers (closed) or
    /// canonical inside/outside sentinels (open), so NodeValue magnitudes in open mode are sign-only
    /// (certified seeds and propagated neighbours return canonical sentinels while uncertified nodes return
    /// the raw FastWindingNumber float, so magnitudes over surface-cell corners may vary between canonical
    /// and raw across parallel thread orders while signs agree; see UnpropagatedNodeValue). With propagation
    /// in closed mode, cached values do not depend on parallel evaluation order; in open mode, certified seeds
    /// and propagated neighbours preserve any previously observed sign.
    ///
    /// With several input meshes, node values are CombineF(winding numbers of all meshes), eg max for a
    /// union (see MeshWindingNumberBoolean); cells overlapping triangles of any mesh are refined.
    /// </summary>
    public class WindingNumberOctree
    {
        public DMesh3 Mesh;
        public DMeshAABBTree3 Spatial;

        /// <summary> all input meshes and their trees (Mesh / Spatial are the first ones) </summary>
        public DMesh3[] Meshes;
        public DMeshAABBTree3[] Spatials;
        /// <summary> combines the winding numbers of the inputs into the node value (null for a single input) </summary>
        public Func<double[], double> CombineF = null;

        /// <summary> extra shift of the leaf grid, in cells, eg an odd fraction so faces at round coordinates miss the nodes </summary>
        public Vector3d GridOffset = Vector3d.Zero;

        public double WindingIso = 0.5;

        /// <summary> octree depth; leaf grid is 2^MaxDepth cells along each axis. Ignored if TargetLeafCellSize > 0 </summary>
        public int MaxDepth = 7;
        /// <summary> if > 0, MaxDepth is chosen so that leaf cells have this size; Build throws for +infinity </summary>
        public double TargetLeafCellSize = 0;
        /// <summary> empty leaf cells kept around the mesh bounds; Build throws for a negative value or one above 2^MaxSupportedDepth (2 * PaddingCells overflowed) </summary>
        public int PaddingCells = 2;

        /// <summary>
        /// If true, evaluate the exact ray-plus-boundary winding number (DMeshAABBTree3.WindingNumber) instead of
        /// FastWindingNumber. Faster and exact (zero dipole error) on closed meshes (including unwelded closed soups)
        /// and open meshes with small boundaries; FastWindingNumber remains faster on disconnected triangle soups.
        /// </summary>
        public bool UseExactWinding = false;

        /// <summary> for closed, consistently oriented meshes, copy neighbour values instead of evaluating (see class comment) </summary>
        public bool PropagateValues = true;
        /// <summary>
        /// only values with |w - WindingIso| above this are copied to neighbours; with propagation they are
        /// computed from the rounded (integer) winding numbers (see NodeValue)
        /// </summary>
        public double PropagateMargin = 0.3;

        public Func<bool> CancelF = () => { return false; };

        /// <summary>
        /// optional: only octree cells for which this returns true are refined (cell min corner and size in
        /// leaf cells), eg to restrict a finer octree to a region
        /// </summary>
        public Func<Vector3i, int, bool> RegionF = null;

        /// <summary>
        /// Minimum input triangle count to enable open-mesh boundary-guarded sign propagation.
        /// Below this size FastWindingNumber (~0.2-1.2 us on small/medium open shells like 47567,
        /// 47564, 45122, and 601642) is faster than checking triangle overlap plus scanning open
        /// edges, so smaller open shells keep the direct evaluation path.
        /// </summary>
        internal const int DefaultOpenPropagateMinTriangles = 32768;

        /// <summary>
        /// Maximum number of open (boundary or inconsistently oriented) edges for open-mesh sign
        /// propagation. Caps the per-edge Biot-Savart bound scan cost so medium/high-boundary open
        /// shells (such as 601642 at 1,248 open edges) and triangle soups keep the direct path.
        /// </summary>
        internal const int DefaultOpenPropagateMaxOpenEdges = 1024;

        internal int OpenPropagateMinTriangles = DefaultOpenPropagateMinTriangles;
        internal int OpenPropagateMaxOpenEdges = DefaultOpenPropagateMaxOpenEdges;

        /// <summary> true when boundary-guarded open-mesh sign propagation is active for the last Build / BuildOnGrid </summary>
        internal bool OpenPropagationActive { get { return openPropagate; } }
        /// <summary> number of nodes whose inside/outside sign was copied along a triangle-free edge in open mode </summary>
        internal int OpenPropagatedNodes { get { return openPropagated; } }

        // outputs
        public Vector3d Origin;
        public double LeafCellSize;
        public int LeafCount;
        public List<Vector3i> SurfaceCells = new List<Vector3i>();
        /// <summary> true if CancelF stopped the last Build / BuildOnGrid: SurfaceCells are then incomplete </summary>
        public bool Cancelled { get { return cancelled; } }
        public int WindingEvaluations { get { return evaluations; } }
        /// <summary> number of nodes with a known winding number (evaluated or propagated) </summary>
        public int NodeCount { get { return openPropagate ? (openNodes == null ? 0 : openNodes.Count) : (cache == null ? 0 : cache.Count); } }

        public WindingNumberOctree(DMesh3 mesh, DMeshAABBTree3 spatial)
            : this(new DMesh3[] { mesh }, new DMeshAABBTree3[] { spatial }, null)
        {
        }

        public WindingNumberOctree(DMesh3[] meshes, DMeshAABBTree3[] spatials, Func<double[], double> combineF)
        {
            if (meshes.Length == 0 || meshes.Length != spatials.Length)
                throw new ArgumentException("WindingNumberOctree: need one tree per mesh");
            if (meshes.Length > 1 && combineF == null)
                throw new ArgumentException("WindingNumberOctree: several meshes need a CombineF");
            Meshes = meshes;
            Spatials = spatials;
            CombineF = combineF;
            Mesh = meshes[0];
            Spatial = spatials[0];
        }


        /// <summary> deepest supported octree (node keys have 21 bits per axis) </summary>
        public const int MaxSupportedDepth = 20;

        /// <summary>
        /// bounds of the triangles of the meshes (empty meshes do not drag in the origin, nor do unused
        /// vertices, which CachedBounds includes)
        /// </summary>
        public static AxisAlignedBox3d Bounds(IEnumerable<DMesh3> meshes)
        {
            AxisAlignedBox3d bounds = AxisAlignedBox3d.Empty;
            foreach (DMesh3 m in meshes)
                if (m.TriangleCount > 0)
                    bounds.Contain(MeshRepairMetrics.TriangleBounds(m));
            return bounds;
        }

        /// <summary>
        /// Octree depth needed for leaf cells of the given size over the bounds; int.MaxValue if there is none: the cell is not a
        /// positive finite number, or the grid cannot be represented: the nodes origin + i * cell must be separate doubles, so the cell has
        /// to be at least 2^-46 of the largest coordinate (64 spacings of doubles; below that, neighbouring nodes coincide or are a few
        /// units apart, and the edge between them has no direction: a flat mesh at x = 1.7e69 with a cell of 0.01 gave NaN directions and
        /// an exception in the hidden-edge test)
        /// </summary>
        public static int RequiredDepth(AxisAlignedBox3d bounds, double cellSize, int paddingCells = 2)
        {
            double largest = Math.Max(Math.Max(Math.Abs(bounds.Min.x), Math.Abs(bounds.Max.x)),
                Math.Max(Math.Max(Math.Abs(bounds.Min.y), Math.Abs(bounds.Max.y)), Math.Max(Math.Abs(bounds.Min.z), Math.Abs(bounds.Max.z))));
            if (!(cellSize > 0) || double.IsInfinity(cellSize) || !(cellSize >= largest * 1.4210854715202004e-14))
                return int.MaxValue;
            double maxDim = Math.Max(bounds.MaxDim, MathUtil.Epsilon);
            double n = maxDim / cellSize + 2 * paddingCells;
            if (!(n < (double)(1 << 30)))
                return int.MaxValue;
            return Math.Max(1, MathUtil.CeilLog2Saturating(n));
        }

        public void Build()
        {
            AxisAlignedBox3d bounds = Bounds(Meshes);
            if (bounds.MaxDim < 0)
                throw new ArgumentException("WindingNumberOctree: no triangles");
            double maxDim = Math.Max(bounds.MaxDim, MathUtil.Epsilon);
            // (an infinite cell gave depth 2 and a NaN Origin with no exception, and negative padding put the mesh's min side outside
            // the grid, #1786)
            if (double.IsPositiveInfinity(TargetLeafCellSize))
                throw new ArgumentException("WindingNumberOctree: TargetLeafCellSize is infinite");
            if (PaddingCells < 0 || PaddingCells > (1 << MaxSupportedDepth))
                throw new ArgumentException("WindingNumberOctree: PaddingCells " + PaddingCells + " is negative or larger than the largest grid");
            int depth = MaxDepth;
            if (TargetLeafCellSize > 0)
                depth = RequiredDepth(bounds, TargetLeafCellSize, PaddingCells);
            if (depth > MaxSupportedDepth)
                throw new ArgumentException("WindingNumberOctree: depth " + depth + " is too large (cell size too small for the bounds, or a grid whose nodes cannot be separate doubles: see RequiredDepth)");
            if (TargetLeafCellSize <= 0 && (1 << depth) <= 2 * PaddingCells)
                throw new ArgumentException("WindingNumberOctree: MaxDepth too small for the padding");
            MaxDepth = depth;
            LeafCount = 1 << depth;
            LeafCellSize = (TargetLeafCellSize > 0) ? TargetLeafCellSize : maxDim / (LeafCount - 2 * PaddingCells);
            Origin = bounds.Min - PaddingCells * LeafCellSize * Vector3d.One - LeafCellSize * GridOffset;
            build();
        }

        /// <summary>
        /// Build on a given leaf grid: 2^depth leaf cells of size leafCellSize along each axis from origin
        /// (eg a finer grid aligned with the grid of another octree, restricted with RegionF). Building again on
        /// the same grid (eg with a larger region) keeps the node values computed so far, unless a mesh, CombineF or
        /// a setting that they depend on changed in between.
        /// </summary>
        public void BuildOnGrid(Vector3d origin, double leafCellSize, int depth)
        {
            if (depth < 1 || depth > MaxSupportedDepth)
                throw new ArgumentException("WindingNumberOctree: depth " + depth + " is not supported");
            if (!origin.IsFinite)
                throw new ArgumentException("WindingNumberOctree: origin is not finite");
            // (#1786: a NaN, zero, negative or infinite cell built on NaN or coinciding node positions)
            if (!(leafCellSize > 0) || double.IsInfinity(leafCellSize))
                throw new ArgumentException("WindingNumberOctree: leaf cell size " + leafCellSize + " is not a positive finite number");
            keepCache = (cache != null || openNodes != null) && origin == Origin && leafCellSize == LeafCellSize && depth == MaxDepth;
            MaxDepth = depth;
            LeafCount = 1 << depth;
            LeafCellSize = leafCellSize;
            Origin = origin;
            build();
        }

        bool keepCache = false;
        // set by any thread of refine that saw CancelF return true (only ever set to true there, so the writes do not race in effect)
        volatile bool cancelled = false;
        double cacheIso, cacheMargin;
        Vector2d[] cacheAccuracy;
        bool cacheExact;
        volatile bool cacheFiltered;        // the cache can hold values of a tree with a TriangleFilterF (set by any thread, also after build)
        int cacheOpenMinTris, cacheOpenMaxEdges;
        Func<double[], double> cacheCombineF;
        DMesh3[] cacheMeshes;               // the meshes of the cached values, and their state then
        int[] cacheStamps;

        // of the fast winding number of a tree
        static Vector2d accuracy(DMeshAABBTree3 tree) { return new Vector2d(tree.FWNBeta, tree.FWNApproxOrder); }

        // the cached values are those of the meshes and the CombineF of today
        bool same_sources()
        {
            if (cacheMeshes == null || cacheMeshes.Length != Meshes.Length || CombineF != cacheCombineF)
                return false;
            for (int i = 0; i < Meshes.Length; ++i)
                if (Meshes[i] != cacheMeshes[i] || Meshes[i].ShapeTimestamp != cacheStamps[i]) return false;
            return true;
        }

        void build()
        {
            // (the code below throws for a tree that is out of date: values of another grid must not outlive that, the next build would take them for its own)
            bool keep = keepCache && same_sources();
            keepCache = false;
            if (keep == false) {
                cache = new ConcurrentDictionary<long, float>(EdgeKeyComparer.Instance);
                notCopyable = new ConcurrentDictionary<long, byte>(EdgeKeyComparer.Instance);
                openNodes = null;
                propagate = openPropagate = false;
            }
            SurfaceCells = new List<Vector3i>();
            bool prop = PropagateValues;
            for (int i = 0; i < Meshes.Length; ++i) {
                prop = prop && Spatials[i].TriangleFilterF == null;     // (the triangles that pass need not be closed)
                if (UseExactWinding) {
                    Spatials[i].WindingNumber(Vector3d.Zero);    // build the exact winding cache before parallel use
                    bool closed = is_closed_and_oriented(Meshes[i]) ||
                        (Spatials[i].WindingNumberIsExactCache &&
                         Spatials[i].GetExactWindingCache().BoundaryCount == 0);
                    prop = prop && closed;
                } else {
                    Spatials[i].FastWindingNumber(Vector3d.Zero);    // build the winding cache before parallel use
                    prop = prop && is_closed_and_oriented(Meshes[i]);
                }
            }

            OpenEdge[] newOpenEdges = null;
            AxisAlignedBox3d newOpenBounds = AxisAlignedBox3d.Empty;
            double newOpenWeightedLen = 0, newOpenMaxEdgeScale = 0;
            bool openProp = PropagateValues && !prop && !UseExactWinding && Meshes.Length == 1 && Spatial.TriangleFilterF == null
                && Spatial.FWNBeta >= 2.0 && !double.IsInfinity(Spatial.FWNBeta) && Spatial.FWNApproxOrder == 2
                && !double.IsNaN(WindingIso) && !double.IsInfinity(WindingIso)
                && Math.Abs(WindingIso) < 0.25 * float.MaxValue
                && Mesh.TriangleCount >= OpenPropagateMinTriangles
                && OpenPropagateMaxOpenEdges > 0
                && collect_open_edges(Mesh, OpenPropagateMaxOpenEdges, out newOpenEdges, out newOpenBounds, out newOpenWeightedLen, out newOpenMaxEdgeScale);
            if (openProp)
                Spatial.EnsureFastWindingBoundCache();

            // the cached values were computed with the same rules (rounded or not, exact or fast, closed or open propagation)
            // (a filter is a function: whether it lets the same triangles pass as last time is not known)
            bool filtered = has_filter();
            keep = keep && !filtered && !cacheFiltered && prop == propagate && openProp == openPropagate
                && WindingIso == cacheIso && PropagateMargin == cacheMargin && UseExactWinding == cacheExact
                && OpenPropagateMinTriangles == cacheOpenMinTris && OpenPropagateMaxOpenEdges == cacheOpenMaxEdges
                && (UseExactWinding || Spatials.Select(accuracy).SequenceEqual(cacheAccuracy));
            if (keep == false) {
                cache = openProp ? null : new ConcurrentDictionary<long, float>(EdgeKeyComparer.Instance);
                notCopyable = openProp ? null : new ConcurrentDictionary<long, byte>(EdgeKeyComparer.Instance);
                openNodes = openProp ? new ConcurrentDictionary<long, OpenNode>(EdgeKeyComparer.Instance) : null;
                openPropagated = 0;
                anyNotCopyable = false;
                evaluations = 0;
            }
            propagate = prop;
            openPropagate = openProp;
            openEdges = openProp ? newOpenEdges : null;
            openBounds = newOpenBounds;
            totalOpenWeightedLen = newOpenWeightedLen;
            openMaxEdgeScale = newOpenMaxEdgeScale;
            openAbsMax = openProp ? abs_max(newOpenBounds) : 0.0;
            openInsideSentinel = openProp ? sentinel_value(WindingIso, true) : 0f;
            openOutsideSentinel = openProp ? sentinel_value(WindingIso, false) : 0f;
            cacheMeshes = (DMesh3[])Meshes.Clone();
            cacheStamps = Meshes.Select(m => m.ShapeTimestamp).ToArray();
            cacheCombineF = CombineF;
            cacheIso = WindingIso;
            cacheMargin = PropagateMargin;
            cacheExact = UseExactWinding;
            cacheFiltered = filtered;
            cacheOpenMinTris = OpenPropagateMinTriangles;
            cacheOpenMaxEdges = OpenPropagateMaxOpenEdges;
            cacheAccuracy = Spatials.Select(accuracy).ToArray();

            cancelled = false;
            ConcurrentBag<Vector3i> cells = new ConcurrentBag<Vector3i>();
            refine(Vector3i.Zero, LeafCount, cells, 0, null);
            SurfaceCells = cells.ToList();
            // deterministic order
            SurfaceCells.Sort((a, b) => a.z != b.z ? a.z.CompareTo(b.z) : (a.y != b.y ? a.y.CompareTo(b.y) : a.x.CompareTo(b.x)));
        }


        bool has_filter()
        {
            foreach (DMeshAABBTree3 spatial in Spatials) {
                if (spatial.TriangleFilterF != null)
                    return true;
            }
            return false;
        }

        /// <summary>
        /// winding number at leaf-grid node (i,j,k), computed (or copied from a neighbour) on first use. With
        /// closed-mesh propagation, values away from WindingIso (by more than PropagateMargin) are computed from the
        /// winding numbers rounded to integers, so they do not depend on whether they were copied. With certified
        /// open-mesh boundary-guarded propagation (FWNBeta >= 2.0, FWNApproxOrder == 2, >= 32,768 tris, 1..1024 open
        /// edges), NodeValue magnitudes are sign-only: certified seeds and propagated neighbours return canonical
        /// inside/outside sentinels while uncertified nodes return raw FastWindingNumber floats, so magnitudes over
        /// surface-cell corners can differ between thread schedules while signs agree. Callers needing raw
        /// magnitudes use PropagateValues = false (or internal UnpropagatedNodeValue near crossings).
        /// Set a TriangleFilterF of the trees before the build: values read or copied after a later change can mix both filters.
        /// </summary>
        public double NodeValue(Vector3i node)
        {
            if (openPropagate)
                return open_node_value(node);
            long key = node_key(node.x, node.y, node.z);
            float value;
            if (cache.TryGetValue(key, out value))
                return value;
            Vector3d pos = Origin + LeafCellSize * new Vector3d(node.x, node.y, node.z);
            if (has_filter())
                cacheFiltered = true;
            if (propagate == false)
                value = evaluate(pos);
            else if (try_copy_from_neighbour(node, pos, out value) == false)
                value = evaluate_rounded(key, pos);
            cache[key] = value;
            return value;
        }

        OpenNode record_certified_open_node(long key, bool inside, float fv, double margin)
        {
            // If another thread already stored a propagated (or evaluated) positive-margin sign for this node,
            // keep cur.Inside and cur.Margin so NodeValue(node) never flips a previously observed sign mid-run.
            return openNodes.AddOrUpdate(
                key,
                (_) => new OpenNode(inside, true, fv, margin),
                (_, cur) => cur.HasUnpropagated ? cur :
                    ((cur.Margin > 0.0) ? new OpenNode(cur.Inside, true, fv, cur.Margin) : new OpenNode(inside, true, fv, margin)));
        }

        OpenNode record_unpropagated_open_node(long key, float fv)
        {
            return openNodes.AddOrUpdate(
                key,
                (_) => new OpenNode(fv > WindingIso, true, fv, -1.0),
                (_, cur) => cur.HasUnpropagated ? cur :
                    ((cur.Margin > 0.0) ? new OpenNode(cur.Inside, true, fv, cur.Margin) : new OpenNode(fv > WindingIso, true, fv, -1.0)));
        }

        /// <summary>
        /// Unpropagated evaluated winding number at leaf-grid node (i,j,k) when open-mesh sign propagation is
        /// active (returns the FastWindingNumber float without propagation, evaluating and caching it lazily if
        /// the node's sign was propagated); identical to NodeValue(node) otherwise.
        /// </summary>
        internal double UnpropagatedNodeValue(Vector3i node)
        {
            if (openPropagate == false)
                return NodeValue(node);
            long key = node_key(node.x, node.y, node.z);
            OpenNode existing;
            if (openNodes.TryGetValue(key, out existing) && existing.HasUnpropagated)
                return existing.UnpropagatedValue;
            Vector3d pos = Origin + LeafCellSize * new Vector3d(node.x, node.y, node.z);
            if (has_filter())
                cacheFiltered = true;
            float fv = evaluate(pos);
            record_unpropagated_open_node(key, fv);
            return fv;
        }

        double open_node_value(Vector3i node)
        {
            long key = node_key(node.x, node.y, node.z);
            OpenNode entry;
            if (openNodes.TryGetValue(key, out entry))
                return (entry.Margin > 0.0) ? (entry.Inside ? openInsideSentinel : openOutsideSentinel) : entry.UnpropagatedValue;

            if (has_filter())
                cacheFiltered = true;       // (also for a copy: the edge to the neighbour is tested against the triangles that pass)
            Vector3d pos = Origin + LeafCellSize * new Vector3d(node.x, node.y, node.z);
            bool inside;
            double remMargin;
            if (try_copy_from_neighbour_open(node, pos, out inside, out remMargin)) {
                var propagated = new OpenNode(inside, false, 0f, remMargin);
                if (openNodes.TryAdd(key, propagated)) {
                    Interlocked.Increment(ref openPropagated);
                    return inside ? openInsideSentinel : openOutsideSentinel;
                }
                if (openNodes.TryGetValue(key, out entry))
                    return (entry.Margin > 0.0) ? (entry.Inside ? openInsideSentinel : openOutsideSentinel) : entry.UnpropagatedValue;
                return inside ? openInsideSentinel : openOutsideSentinel;
            }

            Interlocked.Increment(ref evaluations);
            double wOrig = Spatial.FastWindingNumberWithBound(pos, WindingIso, out double wCert, out double bound);
            float fv = (float)wOrig;
            double margin = Math.Abs(wCert - WindingIso) - bound;
            bool certified;
            bool seedInside;
            if (wCert == wOrig) {
                margin -= Math.Abs(wOrig - fv);
                certified = margin > 0.0 && !double.IsInfinity(margin) && ((fv > WindingIso) == (wOrig > WindingIso));
                seedInside = fv > WindingIso;
            } else {
                certified = margin > 0.0 && !double.IsInfinity(margin);
                seedInside = certified ? (wCert > WindingIso) : (fv > WindingIso);
            }
            if (!certified)
                margin = -1.0;

            OpenNode stored = record_certified_open_node(key, seedInside, fv, margin);
            return (stored.Margin > 0.0) ? (stored.Inside ? openInsideSentinel : openOutsideSentinel) : stored.UnpropagatedValue;
        }

        // With propagation, a node gets either its own value or a copy of a neighbour's, depending on which
        // neighbours the other threads have evaluated first. Off the surface of closed, oriented meshes the
        // winding numbers are integers, so values that may be copied (|value - WindingIso| > PropagateMargin)
        // are computed from the rounded winding numbers: then a copy equals the node's own value and the result
        // does not depend on the thread timing (without this, the fast winding number error of the two differed
        // in the last digits and moved contour vertices). Values that rounding would move into the margin or
        // across WindingIso (a large approximation error) are kept as they are and never copied.
        // (the margin is tested on the stored float, as try_copy_from_neighbour does)
        float evaluate_rounded(long key, Vector3d pos)
        {
            Interlocked.Increment(ref evaluations);
            double value, rounded;
            if (Meshes.Length == 1) {
                value = UseExactWinding ? Spatial.WindingNumber(pos) : Spatial.FastWindingNumber(pos);
                rounded = Math.Round(value);
            } else {
                double[] w = winding_numbers(pos);
                value = CombineF(w);
                for (int i = 0; i < w.Length; ++i)
                    w[i] = Math.Round(w[i]);
                rounded = CombineF(w);
            }
            float fv = (float)value, fr = (float)rounded;
            // a small negative winding number rounds to -0: a node's own value must have the bits of a copy from a neighbour
            // whose winding number rounded to +0 (#1878; the sign of zero otherwise followed the thread schedule)
            if (fr == 0)
                fr = 0;
            if (Math.Abs(fv - WindingIso) <= PropagateMargin)
                return fv;
            if (Math.Abs(fr - WindingIso) > PropagateMargin && (fr > WindingIso) == (fv > WindingIso))
                return fr;
            notCopyable[key] = 0;
            anyNotCopyable = true;
            return fv;
        }

        // nodes whose value is outside the margin but must not be copied (see evaluate_rounded)
        ConcurrentDictionary<long, byte> notCopyable;
        volatile bool anyNotCopyable;

        // the winding number is piecewise constant (an integer) only for a closed, consistently oriented
        // mesh: an edge whose two triangles run along it in the same direction acts like a boundary
        static bool is_closed_and_oriented(DMesh3 mesh)
        {
            foreach (int eid in mesh.EdgeIndices()) {
                Index2i et = mesh.GetEdgeT(eid);
                if (et.b == DMesh3.InvalidID)
                    return false;
                Index2i ev = mesh.GetEdgeV(eid);
                if (IndexUtil.find_tri_ordered_edge(ev.a, ev.b, mesh.GetTriangle(et.a)) >= 0 ==
                    IndexUtil.find_tri_ordered_edge(ev.a, ev.b, mesh.GetTriangle(et.b)) >= 0)
                    return false;
            }
            return true;
        }

        float evaluate(Vector3d pos)
        {
            Interlocked.Increment(ref evaluations);
            return Meshes.Length == 1 && UseExactWinding == false ? Spatial.FastWindingFloat(pos) : (float)Evaluate(pos);
        }

        /// <summary> node value at an arbitrary point (single winding number, or CombineF of all) </summary>
        public double Evaluate(Vector3d pos)
        {
            if (Meshes.Length == 1)
                return UseExactWinding ? Spatial.WindingNumber(pos) : Spatial.FastWindingNumber(pos);
            return CombineF(winding_numbers(pos));
        }

        double[] winding_numbers(Vector3d pos)
        {
            double[] w = new double[Meshes.Length];
            if (UseExactWinding) {
                for (int i = 0; i < Meshes.Length; ++i)
                    w[i] = Spatials[i].WindingNumber(pos);
            } else {
                for (int i = 0; i < Meshes.Length; ++i)
                    w[i] = Spatials[i].FastWindingNumber(pos);
            }
            return w;
        }


        static readonly Vector3i[] axis_neighbours = {
            new Vector3i(-1, 0, 0), new Vector3i(1, 0, 0), new Vector3i(0, -1, 0),
            new Vector3i(0, 1, 0), new Vector3i(0, 0, -1), new Vector3i(0, 0, 1) };

        bool try_copy_from_neighbour(Vector3i node, Vector3d pos, out float value)
        {
            value = 0;
            for (int k = 0; k < 6; ++k) {
                Vector3i nb = node + axis_neighbours[k];
                float nbValue;
                long nbKey = node_key(nb.x, nb.y, nb.z);
                if (cache.TryGetValue(nbKey, out nbValue) == false || (anyNotCopyable && notCopyable.ContainsKey(nbKey)))
                    continue;
                if (Math.Abs(nbValue - WindingIso) <= PropagateMargin)
                    continue;
                // does any triangle touch the grid edge from the neighbour to this node? Tested against a thin
                // box around the edge, not with a ray: a ray through a shared edge or vertex of two triangles
                // can miss both, and a wrongly copied value then spreads through the whole region.
                Vector3d nbPos = Origin + LeafCellSize * new Vector3d(nb.x, nb.y, nb.z);
                Vector3d halfExtents = 1e-3 * LeafCellSize * Vector3d.One;
                halfExtents[k / 2] = 0.5 * LeafCellSize * (1 + 1e-3);
                bool crossed = false;
                for (int i = 0; i < Meshes.Length && crossed == false; ++i)
                    crossed = triangles_overlap(Meshes[i], Spatials[i], 0.5 * (pos + nbPos), halfExtents);
                if (crossed)
                    continue;
                value = nbValue;
                return true;
            }
            return false;
        }


        ConcurrentDictionary<long, float> cache;
        bool propagate;
        int evaluations;

        readonly struct OpenEdge
        {
            public readonly Vector3d A, B, AB, U;
            public readonly double Scale, InvU2, WeightedLen;
            public OpenEdge(Vector3d a, Vector3d b, Vector3d ab, double scale, Vector3d u, double invU2, double weightedLen)
            {
                A = a; B = b; AB = ab; Scale = scale; U = u; InvU2 = invU2; WeightedLen = weightedLen;
            }
        }

        readonly struct OpenNode
        {
            public readonly bool Inside;
            public readonly bool HasUnpropagated;
            public readonly float UnpropagatedValue;
            public readonly double Margin;
            public OpenNode(bool inside, bool hasUnpropagated, float unpropagatedValue, double margin)
            {
                Inside = inside; HasUnpropagated = hasUnpropagated; UnpropagatedValue = unpropagatedValue; Margin = margin;
            }
        }

        ConcurrentDictionary<long, OpenNode> openNodes;
        bool openPropagate;
        OpenEdge[] openEdges;
        AxisAlignedBox3d openBounds;
        double totalOpenWeightedLen, openMaxEdgeScale, openAbsMax;
        float openInsideSentinel, openOutsideSentinel;
        int openPropagated;

        static double abs_max(Vector3d v)
        {
            return Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
        }

        static double abs_max(AxisAlignedBox3d b)
        {
            return Math.Max(abs_max(b.Min), abs_max(b.Max));
        }

        static bool is_finite(Vector3d v)
        {
            return !double.IsNaN(v.x) && !double.IsInfinity(v.x)
                && !double.IsNaN(v.y) && !double.IsInfinity(v.y)
                && !double.IsNaN(v.z) && !double.IsInfinity(v.z);
        }

        static double safe_length(Vector3d v)
        {
            double m = Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
            if (!(m > 0.0) || double.IsInfinity(m))
                return m;
            return m * Math.Sqrt((v / m).LengthSquared);
        }

        static float sentinel_value(double iso, bool inside)
        {
            double v = (iso == 0.5) ? (inside ? 1.0 : 0.0) : (inside ? (iso + 1.0) : (iso - 1.0));
            float fv = (float)v;
            if (fv == 0.0f)
                fv = 0.0f;   // normalize -0.0f to +0.0f
            if (inside ? !(fv > iso) : !(fv < iso)) {
                double step = Math.Max(1.0, Math.Abs(iso) * 1e-6);
                fv = (float)(inside ? iso + step : iso - step);
            }
            return fv;
        }

        static bool collect_open_edges(DMesh3 mesh, int maxEdges, out OpenEdge[] edges, out AxisAlignedBox3d bounds, out double totalWeightedLen, out double maxEdgeScale)
        {
            var list = new List<OpenEdge>();
            bounds = AxisAlignedBox3d.Empty;
            totalWeightedLen = 0.0;
            maxEdgeScale = 0.0;
            int openCount = 0;
            foreach (int eid in mesh.EdgeIndices()) {
                Index2i et = mesh.GetEdgeT(eid);
                Index2i ev = mesh.GetEdgeV(eid);
                int weight = 0;
                if (et.b == DMesh3.InvalidID) {
                    weight = 1;
                } else {
                    Index3i ta = mesh.GetTriangle(et.a), tb = mesh.GetTriangle(et.b);
                    if ((IndexUtil.find_tri_ordered_edge(ev.a, ev.b, ref ta) >= 0) ==
                        (IndexUtil.find_tri_ordered_edge(ev.a, ev.b, ref tb) >= 0))
                        weight = 2;
                }
                if (weight == 0)
                    continue;
                if (openCount >= maxEdges) {
                    edges = null; bounds = AxisAlignedBox3d.Empty; totalWeightedLen = 0.0; maxEdgeScale = 0.0;
                    return false;
                }
                ++openCount;
                Vector3d pa = mesh.GetVertex(ev.a), pb = mesh.GetVertex(ev.b);
                if (!is_finite(pa) || !is_finite(pb)) {
                    edges = null; bounds = AxisAlignedBox3d.Empty; totalWeightedLen = 0.0; maxEdgeScale = 0.0;
                    return false;
                }
                bounds.Contain(pa);
                bounds.Contain(pb);
                Vector3d ab = pb - pa;
                double scale = Math.Max(Math.Abs(ab.x), Math.Max(Math.Abs(ab.y), Math.Abs(ab.z)));
                if (double.IsNaN(scale) || double.IsInfinity(scale)) {
                    edges = null; bounds = AxisAlignedBox3d.Empty; totalWeightedLen = 0.0; maxEdgeScale = 0.0;
                    return false;
                }
                if (scale == 0.0)
                    continue;   // degenerate zero-length open edge contributes 0 to Biot-Savart bound
                if (scale > maxEdgeScale)
                    maxEdgeScale = scale;
                Vector3d u = ab / scale;
                double u2 = u.LengthSquared;
                double wlen = weight * (scale * Math.Sqrt(u2));
                if (double.IsInfinity(wlen)) {
                    edges = null; bounds = AxisAlignedBox3d.Empty; totalWeightedLen = 0.0; maxEdgeScale = 0.0;
                    return false;
                }
                totalWeightedLen += wlen;
                if (double.IsInfinity(totalWeightedLen)) {
                    edges = null; bounds = AxisAlignedBox3d.Empty; totalWeightedLen = 0.0; maxEdgeScale = 0.0;
                    return false;
                }
                list.Add(new OpenEdge(pa, pb, ab, scale, u, 1.0 / u2, wlen));
            }
            if (openCount == 0) {
                edges = null; bounds = AxisAlignedBox3d.Empty; totalWeightedLen = 0.0; maxEdgeScale = 0.0;
                return false;
            }
            edges = list.ToArray();
            return true;
        }

        // Conservative upper bound on |w_exact(b) - w_exact(a)| along the triangle-free grid edge [a, b]
        // of length h = LeafCellSize and midpoint mid = 0.5 * (a + b) for a mesh with exterior edges dM:
        //
        //   1. Exact gradient (Helmholtz / Biot-Savart, Jacobson et al. 2013; Barill et al. 2018):
        //      Off the surface, grad w(x) = -1/(4*pi) sum_k w_k int_0^1 ((B_k - A_k) x (x - gamma_k(s))) / |x - gamma_k(s)|^3 ds
        //      where w_k = 1 for a boundary edge and w_k = 2 for an inconsistently oriented interior edge.
        //      By |u x v| <= |u| |v|, |(B_k - A_k) x r| / |r|^3 <= L_k / |r|^2, so
        //      |grad w(x)| <= 1/(4*pi) sum_k w_k L_k / dist(x, seg_k)^2.
        //   2. Step integral over [a, b]: every x on [a, b] satisfies |x - mid| <= h/2, so
        //      dist(x, seg_k) >= max(0, dist(mid, seg_k) - h/2). Writing d_k = dist(mid, seg_k) - h/2:
        //      |w_exact(b) - w_exact(a)| <= int_a^b |grad w(x)| dx <= (h / (4*pi)) sum_k w_k L_k / d_k^2.
        //   3. Floating-point margin & 2^k scale invariance:
        //      - halfSpan = 0.5 * h * (1 + 1e-6), coordinate-difference slack 1e-14 * (|mid|_inf + |dM|_inf),
        //        and 1e-12 * (scale_k + dist_k) strictly lower-bound d_k; OpenBoundFactor = (1 + 1e-6) / (4*pi)
        //        covers sum rounding.
        //      - Written via dimensionless ratios (h / d_k) * (w_k L_k / d_k), so scaling the mesh and grid
        //        by any 2^k avoids d^2 overflow/underflow down to ~2^-200 .. 2^+200 and keeps the bound scale-free.
        //   4. Certified FastWindingNumber margin: edge_open_bound bounds the exact winding variation;
        //      seeds certify |w_cert - WindingIso| minus the signed order-3 + order-4 remainder bound (including
        //      rounding slop), guaranteeing a strictly positive provable sign margin before propagation.
        double edge_open_bound(Vector3d mid, double maxAllowed)
        {
            if (openEdges.Length == 0)
                return 0.0;
            double h = LeafCellSize;
            double halfSpan = 0.5 * h * (1.0 + 1e-6);
            double coordSlack = 1e-14 * abs_max(mid) + 1e-14 * openAbsMax;
            const double OpenBoundFactor = (1.0 + 1e-6) / (4.0 * Math.PI);

            // O(1) bounding-box shortcut when all open edges are far enough away
            Vector3d bd = Vector3d.Zero;
            for (int c = 0; c < 3; ++c) {
                double v = mid[c], mn = openBounds.Min[c], mx = openBounds.Max[c];
                if (v < mn) bd[c] = mn - v;
                else if (v > mx) bd[c] = v - mx;
            }
            double boxDist = safe_length(bd);
            double dBox = boxDist - halfSpan - 1e-12 * boxDist - 1e-12 * openMaxEdgeScale - coordSlack;
            if (!double.IsPositiveInfinity(maxAllowed) && dBox > 0.0) {
                double boxBound = (h / dBox) * (totalOpenWeightedLen / dBox) * OpenBoundFactor;
                if (boxBound <= 0.25 * maxAllowed)
                    return boxBound;
            }

            double sum = 0.0;
            for (int k = 0; k < openEdges.Length; ++k) {
                ref readonly OpenEdge s = ref openEdges[k];
                Vector3d am = mid - s.A;
                double t = (am.Dot(s.U) / s.Scale) * s.InvU2;
                Vector3d diff = (t <= 0.0) ? am : ((t >= 1.0) ? (mid - s.B) : (am - t * s.AB));
                double dist = safe_length(diff);
                double d = dist - halfSpan - 1e-12 * s.Scale - 1e-12 * dist - coordSlack;
                if (!(d > 0.0))
                    return double.PositiveInfinity;
                sum += (h / d) * (s.WeightedLen / d);
                if (sum * OpenBoundFactor > maxAllowed)
                    return double.PositiveInfinity;
            }
            return sum * OpenBoundFactor;
        }

        internal double EdgeOpenBoundForTests(Vector3d mid, double maxAllowed = double.PositiveInfinity)
        {
            if (!openPropagate || openEdges == null)
                return double.NaN;
            return edge_open_bound(mid, maxAllowed);
        }

        bool try_copy_from_neighbour_open(Vector3i node, Vector3d pos, out bool inside, out double remMargin)
        {
            inside = false;
            remMargin = -1.0;
            int doneMask = 0;

            while (doneMask != 63) {
                int bestK = -1;
                double bestMargin = 0.0;
                bool bestInside = false;
                for (int k = 0; k < 6; ++k) {
                    if ((doneMask & (1 << k)) != 0)
                        continue;
                    Vector3i nb = node + axis_neighbours[k];
                    OpenNode nbNode;
                    if (openNodes.TryGetValue(node_key(nb.x, nb.y, nb.z), out nbNode) == false
                        || !(nbNode.Margin > 0.0) || double.IsInfinity(nbNode.Margin)) {
                        doneMask |= 1 << k;
                        continue;
                    }
                    if (nbNode.Margin > bestMargin) {
                        bestMargin = nbNode.Margin;
                        bestK = k;
                        bestInside = nbNode.Inside;
                    }
                }
                if (bestK < 0)
                    return false;
                doneMask |= 1 << bestK;

                Vector3i bestNb = node + axis_neighbours[bestK];
                Vector3d nbPos = Origin + LeafCellSize * new Vector3d(bestNb.x, bestNb.y, bestNb.z);
                Vector3d mid = 0.5 * (pos + nbPos);
                double bound = edge_open_bound(mid, bestMargin);
                if (!(bound < bestMargin))
                    continue;
                Vector3d halfExtents = 1e-3 * LeafCellSize * Vector3d.One;
                halfExtents[bestK / 2] = 0.5 * LeafCellSize * (1 + 1e-3);
                if (triangles_overlap(Mesh, Spatial, mid, halfExtents))
                    continue;
                inside = bestInside;
                remMargin = bestMargin - bound;
                return true;
            }
            return false;
        }

        // biased, so nodes slightly outside the grid (sparse expansion) have distinct keys
        const int KeyBias = 1 << 19;
        static long node_key(int i, int j, int k)
        {
            return (long)(i + KeyBias) | ((long)(j + KeyBias) << 21) | ((long)(k + KeyBias) << 42);
        }


        // tris: per mesh, the triangles that overlap the parent cell (null at the root: all, via the tree). A
        // triangle that does not overlap a cell (enlarged by 1e-3 of its size) cannot overlap its children (their
        // enlarged boxes lie inside it, with a margin of 5e-4 of the parent's size), so the children test only
        // those instead of querying the tree of the whole mesh.
        void refine(Vector3i min, int size, ConcurrentBag<Vector3i> cells, int level, int[][] tris)
        {
            if (CancelF()) {
                cancelled = true;
                return;
            }
            if (RegionF != null && RegionF(min, size) == false)
                return;
            // input triangles overlapping the cell (slightly enlarged, so triangles exactly on a cell
            // face count for both cells)
            double halfSize = 0.5 * size * LeafCellSize;
            Vector3d center = Origin + LeafCellSize * new Vector3d(min.x, min.y, min.z) + halfSize * Vector3d.One;
            int[][] mine;
            bool overlap = overlapping_triangles(center, halfSize * (1 + 1e-6), tris, size > 1, out mine);
            if (overlap == false && corners_cross_iso(min, size) == false)
                return;
            if (size == 1) {
                cells.Add(min);
                return;
            }
            int half = size / 2;
            Vector3i[] children = new Vector3i[8];
            for (int c = 0; c < 8; ++c)
                children[c] = min + half * new Vector3i(c & 1, (c >> 1) & 1, (c >> 2) & 1);
            if (level < 2)
                gParallel.ForEach(children, (child) => refine(child, half, cells, level + 1, mine));
            else
                foreach (Vector3i child in children)
                    refine(child, half, cells, level + 1, mine);
        }


        // true if any triangle overlaps the box; with collect, mine gets the triangles per mesh that overlap the box
        // enlarged by 1e-3 of its size (the margin keeps a child's box inside it despite the rounding of the box centres,
        // also far from the origin); without collect, the search stops at the first and mine is incomplete
        bool overlapping_triangles(Vector3d center, double halfSize, int[][] candidates, bool collect, out int[][] mine)
        {
            mine = new int[Meshes.Length][];
            bool any = false;
            Vector3d halfExtents = halfSize * Vector3d.One, wideExtents = (halfSize * (1 + ListMargin)) * Vector3d.One;
            for (int i = 0; i < Meshes.Length; ++i) {
                if (candidates == null) {
                    if (collect) {
                        var found = new List<int>();
                        any |= collect_overlapping(Meshes[i], Spatials[i], center, halfExtents, wideExtents, found);
                        mine[i] = found.ToArray();
                    } else {
                        mine[i] = null;
                        if (triangles_overlap(Meshes[i], Spatials[i], center, halfExtents)) { any = true; break; }
                    }
                    continue;
                }
                int[] cand = candidates[i];
                List<int> keep = collect ? new List<int>() : null;
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                for (int k = 0; k < cand.Length; ++k) {
                    Meshes[i].GetTriVertices(cand[k], ref a, ref b, ref c);
                    Vector3d ra = a - center, rb = b - center, rc = c - center;
                    if (collect == false) {
                        if (TriangleBoxOverlap(ra, rb, rc, halfExtents))
                            return true;
                    } else if (TriangleBoxOverlap(ra, rb, rc, wideExtents)) {
                        keep.Add(cand[k]);
                        if (any == false && TriangleBoxOverlap(ra, rb, rc, halfExtents))
                            any = true;
                    }
                }
                mine[i] = collect ? keep.ToArray() : null;
            }
            return any;
        }

        const double ListMargin = 1e-3;

        // adds the triangles overlapping the wide box to found; true if one overlaps the narrow one
        static bool collect_overlapping(DMesh3 mesh, DMeshAABBTree3 spatial, Vector3d center, Vector3d halfExtents, Vector3d wideExtents, List<int> found)
        {
            AxisAlignedBox3d box = new AxisAlignedBox3d(center - wideExtents, center + wideExtents);
            bool any = false;
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            var traversal = new DMeshAABBTree3.TreeTraversal() {
                NextBoxDF = (treeBox, depth) => box.Intersects(treeBox),
                NextTriangleF = (tid) => {
                    mesh.GetTriVertices(tid, ref a, ref b, ref c);
                    Vector3d ra = a - center, rb = b - center, rc = c - center;
                    if (TriangleBoxOverlap(ra, rb, rc, wideExtents)) {
                        found.Add(tid);
                        if (any == false && TriangleBoxOverlap(ra, rb, rc, halfExtents))
                            any = true;
                    }
                }
            };
            spatial.DoTraversal(traversal);
            return any;
        }

        internal static bool triangles_overlap(DMesh3 mesh, DMeshAABBTree3 spatial, Vector3d center, Vector3d halfExtents)
        {
            AxisAlignedBox3d box = new AxisAlignedBox3d(center - halfExtents, center + halfExtents);
            bool found = false;
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            var traversal = new DMeshAABBTree3.TreeTraversal() {
                NextBoxDF = (treeBox, depth) => found == false && box.Intersects(treeBox),
                NextTriangleF = (tid) => {
                    if (found) return;
                    mesh.GetTriVertices(tid, ref a, ref b, ref c);
                    if (TriangleBoxOverlap(a - center, b - center, c - center, halfExtents))
                        found = true;
                }
            };
            spatial.DoTraversal(traversal);
            return found;
        }


        /// <summary>
        /// Separating axis test (Akenine-Moller) of a triangle against the cube [-h,h]^3; the triangle
        /// vertices are given relative to the cube center.
        /// </summary>
        public static bool TriangleBoxOverlap(Vector3d v0, Vector3d v1, Vector3d v2, double h)
        {
            return TriangleBoxOverlap(v0, v1, v2, h * Vector3d.One);
        }

        /// <summary> as above, for the box [-h.x,h.x] x [-h.y,h.y] x [-h.z,h.z] </summary>
        public static bool TriangleBoxOverlap(Vector3d v0, Vector3d v1, Vector3d v2, Vector3d h)
        {
            // box face normals
            for (int k = 0; k < 3; ++k) {
                double mn = Math.Min(v0[k], Math.Min(v1[k], v2[k])), mx = Math.Max(v0[k], Math.Max(v1[k], v2[k]));
                if (mn > h[k] || mx < -h[k])
                    return false;
            }
            // triangle plane
            Vector3d e0 = v1 - v0, e1 = v2 - v1, e2 = v0 - v2;
            Vector3d n = e0.Cross(e1);
            double r = h.x * Math.Abs(n.x) + h.y * Math.Abs(n.y) + h.z * Math.Abs(n.z);
            if (Math.Abs(n.Dot(v0)) > r)
                return false;
            // edge x box axis
            Vector3d[] edges = { e0, e1, e2 };
            for (int ei = 0; ei < 3; ++ei) {
                for (int k = 0; k < 3; ++k) {
                    Vector3d axis = Vector3d.Zero;
                    axis[k] = 1;
                    axis = edges[ei].Cross(axis);
                    double p0 = axis.Dot(v0), p1 = axis.Dot(v1), p2 = axis.Dot(v2);
                    double rad = h.x * Math.Abs(axis.x) + h.y * Math.Abs(axis.y) + h.z * Math.Abs(axis.z);
                    if (Math.Min(p0, Math.Min(p1, p2)) > rad || Math.Max(p0, Math.Max(p1, p2)) < -rad)
                        return false;
                }
            }
            return true;
        }


        // an iso crossing between the corners of the cell
        bool corners_cross_iso(Vector3i min, int size)
        {
            bool inside0 = NodeValue(min) > WindingIso;
            for (int c = 1; c < 8; ++c) {
                Vector3i node = min + size * new Vector3i(c & 1, (c >> 1) & 1, (c >> 2) & 1);
                if ((NodeValue(node) > WindingIso) != inside0)
                    return true;
            }
            return false;
        }
    }
}
