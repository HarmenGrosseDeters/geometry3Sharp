using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using System.Diagnostics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

// DMeshAABBTree3: this file holds Build(), the traversal, the top-down midpoint build and the box tests. Further parts:
//   DMeshAABBTree.Nearest.cs: nearest triangle and nearest vertex queries
//   DMeshAABBTree.Rays.cs: ray and segment queries against the triangles
//   DMeshAABBTree.Intersections.cs: intersection tests with triangles, meshes and other trees, and the nearest pair of two trees
//   DMeshAABBTree.Winding.cs: the winding number, exact through the cache or by the hierarchy of boundary edges
//   DMeshAABBTree.FastWinding.cs: the fast winding number and the building of its expansions
//   DMeshAABBTree.WindingBound.cs: the certified error bound of the fast winding number
//   DMeshAABBTree.Build.cs: the sorted and parallel top-down builds and the bottom-up build from one-rings
namespace g3
{
    /// <summary>
    /// Hierarchical Axis-Aligned-Bounding-Box tree for a DMesh3 mesh.
    /// This class supports a variety of spatial queries, listed below.
    /// 
    /// You must call Build() (or pass autoBuild = true to the constructor) before any query.
    /// The tree does not update itself: if the mesh is modified afterwards (any vertex position or
    /// topology change, see DMesh3.ShapeTimestamp), queries throw an Exception until Build() is called again.
    /// Check IsValid to see if a rebuild is needed. Building is roughly O(n log n); queries are typically O(log n).
    /// Queries return triangle/vertex IDs (DMesh3.InvalidID if nothing is found); use the MeshQueries
    /// helpers (eg MeshQueries.TriangleDistance, MeshQueries.TriangleIntersection) to get points and distances.
    /// Ray queries require a normalized ray direction.
    /// 
    /// Various construction strategies are also available, the default is the
    /// fastest to build but if you are doing a *lot* of queries, you might experiment
    /// with the others (eg TopDownMedian)
    /// 
    /// Available queries:
    ///   - FindNearestTriangle(point, maxdist)
    ///   - FindNearestHitTriangle(ray, maxdist)
    ///   - FindAllHitTriangles(ray, maxdist)
    ///   - TestIntersection(triangle)
    ///   - TestIntersection(mesh)
    ///   - TestIntersection(otherAABBTree)
    ///   - FindAllIntersections(otherAABBTree)
    ///   - FindNearestTriangles(otherAABBTree, maxdist)
    ///   - IsInside(point)
    ///   - WindingNumber(point)
    ///   - FastWindingNumber(point)
    ///   - DoTraversal(generic_traversal_object)
    /// 
    /// Supported input range (docs/internal/QA.md 2.5a): coordinate magnitudes up to 2^1000 (about 1e301) for the ray queries,
    /// IsInside and the winding numbers (fuzzed to there, MeshFuzzPilot); the squared distances of the nearest queries
    /// are representable for a mesh extent between 2^-450 and 2^450. Subnormal coordinates are fine for the queries, but
    /// a scaling by 2^k is exact only for normal numbers. Non-finite coordinates are outside.
    /// 
    /// </summary>
    public partial class DMeshAABBTree3 : ISpatial
    {
        protected DMesh3 mesh;
        protected int mesh_timestamp;

        /// <summary>
        /// Create a tree for mesh m. If autoBuild is true, Build() is called immediately with the default strategy,
        /// otherwise you must call Build() before running queries.
        /// </summary>
        public DMeshAABBTree3(DMesh3 m, bool autoBuild = false)
        {
            mesh = m;
            if (autoBuild)
                Build();
        }


        /// <summary> The mesh this tree was created for </summary>
        public DMesh3 Mesh { get { return mesh; } }


        /// <summary>
        /// If non-null, only triangle IDs that pass this filter (ie filter is true) are considered
        /// by the queries. Can be changed between queries without rebuilding the tree.
        /// WindingNumber and FastWindingNumber then add up the triangles that pass one by one: right, but as slow as the
        /// number of triangles (their caches hold the whole mesh). For many such queries build a tree of a submesh.
        /// </summary>
        public Func<int, bool> TriangleFilterF = null;


        /// <summary>
        /// Top-down build strategies will put at most this many triangles into a box (values below 2 count as 2).
        /// Larger value == shallower trees, but leaves cost more to test
        /// </summary>
        public int TopDownLeafMaxTriCount = 4;

        /// <summary>
        /// Bottom-up FastVolumeMetric cluster policy sorts available boxes along an axis
        /// and then proceeds from min to max, greedily grouping best-pairs. This value determines
        /// the range of the greedy search. Larger == slower but better bounding
        /// (at least in theory...). Values below 1 count as 1.
        /// </summary>
        public int BottomUpClusterLookahead = 10;


        /// <summary>
        /// How should we build the tree? See the comments on each value.
        /// </summary>
        public enum BuildStrategy
        {
            Default,                // currently TopDownMidpoint

            TopDownMidpoint,        // Recursively split triangle set by midpoint of axis interval.
                                    //   This is the fastest and usually produces lower total-volume trees than bottom-up.
                                    //   Resulting trees are unbalanced, though.
            BottomUpFromOneRings,   // Construct leaf layer based on triangle one-rings, and then
                                    //   cluster boxes to build tree upward. Various cluster policies (below).
                                    //   About 2.5x slower than TopDownMidpoint. Trees are basically balanced, although
                                    //   current approach to clustering odd-count layers is to duplicate the extra box.
            TopDownMedian           // Like TopDownMidpoint except we sort the triangle lists at each step and split on the median.
                                    //   2-4x slower than TopDownMidpoint, but trees are generally more efficient and balanced.
        }

        /// <summary>
        /// Box clustering policy for BuildStrategy.BottomUpFromOneRings (ignored by the top-down strategies).
        /// </summary>
        public enum ClusterPolicy
        {
            Default,               // currently FastVolumeMetric
            Fastest,               // sort list and then just cluster sequential boxes. 
                                   //   Tree efficiency suffers, but fast.
            FastVolumeMetric,      // sort list and then check next N boxes for best cluster. Only slightly slower than
                                   //   sequential clustering but trees are often quite a bit more efficient.
            MinimalVolume          // compute full pair matrix at each step (N^2), and sequentially pick out best pairs.
                                   //   this usually does quite a bit better job, but it is unusable for large tri counts.
        }


        /// <summary>
        /// Build (or rebuild) the tree for the current state of the mesh. Must be called before any query,
        /// and again after the mesh is modified. Policy only matters for bottom-up strategies.
        /// </summary>
        public void Build(BuildStrategy eStrategy = BuildStrategy.TopDownMidpoint, 
                          ClusterPolicy ePolicy = ClusterPolicy.Default)
        {
            if (mesh.TriangleCount == 0)
                build_top_down(false);
            else if (eStrategy == BuildStrategy.BottomUpFromOneRings)
                build_by_one_rings(ePolicy);
            else if (eStrategy == BuildStrategy.TopDownMedian)
                build_top_down(true);
            else if (eStrategy == BuildStrategy.TopDownMidpoint)
                build_top_down(false);
            else if (eStrategy == BuildStrategy.Default)
                build_top_down(false);
            DropDirectionBounds();
            mesh_timestamp = mesh.ShapeTimestamp;
            exact_winding_cache_timestamp = -1;
            exact_winding_cache = null;
            winding_cache_timestamp = -1;               // (a rebuild renumbers the boxes: the caches per box are stale)
            fast_winding_cache_timestamp = -1;
            fast_winding_bound_cache_timestamp = -1;
            drop_flat_nearest();
            box_eps = ComputeBoxPadding(mesh.TriangleCount == 0 ? Vector3d.Zero : box_centers[root_index],
                                        mesh.TriangleCount == 0 ? Vector3d.Zero : box_extents[root_index]);
        }


        /// <summary>
        /// True if the tree was built for the current mesh shape (ShapeTimestamp unchanged since Build()).
        /// If false (also before the first Build()), queries will throw.
        /// </summary>
        public bool IsValid { get { return box_to_index != null && mesh_timestamp == mesh.ShapeTimestamp; } }







        /// <summary>
        /// Does this ISpatial support IsInside() test (yes!)
        /// </summary>
        public bool SupportsPointContainment { get { return true; } }

        /// <summary>
        /// Returns true if point p is inside this mesh, using a ray-crossing parity test: a ray in a fixed
        /// direction is cast from p and the point is inside if it crosses the surface an odd number of times. The
        /// crossings are exact, with a symbolic perturbation of the ray (ExactRayTriangle.RayHitPerturbedDirection): a ray
        /// through an edge or a vertex crosses it once, a ray in the plane of a triangle not at all, so the parity is right for every closed mesh (each edge in
        /// two triangles) without self-intersections and every p off its surface (p on the surface: either answer).
        /// For open, non-manifold, self-intersecting or noisy meshes the parity has no meaning: use
        /// WindingNumber(p) &gt; 0.5 (the general inside test for such inputs is ROADMAP Phase 5 #5, generalized
        /// winding numbers).
        /// </summary>
        public virtual bool IsInside(Vector3d p)
        {
            // This is a raycast crossing-count test, which is not ideal!
            // Only works for closed meshes.

            //AxisAlignedBox3f bounds = get_box(root_index);
            //Vector3d outside = bounds.Center + 2 * bounds.Diagonal;

            //Vector3d rayDir = Vector3d.AxisX;

            // [RMS] this is just a random direction I picked...
            Vector3d rayDir = new Vector3d(0.331960519038825,0.462531727525156,0.822111072077288);

            //Vector3d rayOrigin = p - 2 * bounds.Width * rayDir;
            Vector3d rayOrigin = p;

            // (the direction as given, not renormalized: the line through p and p + rayDir)
            int nHits = CountCrossings(rayOrigin, rayDir);

            return (nHits % 2) != 0;
        }

        /// <summary>
        /// The number of crossings of the ray from origin along direction (need not be normalized) with the mesh,
        /// each counted once (ExactRayTriangle.RayHitPerturbedDirection: a ray through an edge or a vertex crosses exactly one
        /// triangle of a closed fan; FindAllHitTriangles counts every triangle there). IsInside's parity.
        /// </summary>
        internal int CountCrossings(Vector3d origin, Vector3d direction)
        {
            if (mesh_timestamp != mesh.ShapeTimestamp)
                throw new Exception("DMeshAABBTree3.IsInside: mesh has been modified since tree construction");
            Ray3d ray = new Ray3d(origin, direction, true);
            Vector3d lineDirection = ExactRayTriangle.LineDirection(ray.Origin, ray.Direction);
            if (boxBounds != null) {
                var bounded = new DirectionRay(this, origin, lineDirection);
                return count_crossings_bounded(root_index, ref ray, ref lineDirection, ref bounded);
            }
            return find_all_hit_triangles(root_index, null, ref ray, ref lineDirection, double.MaxValue, true);
        }







        /// <summary>
        /// Instances of this class can be passed in to the DoTraversal() function to implement your
        /// own tree-traversal queries.
        /// NextBoxF() is called for each box node below the root (the root's box is Bounds; a mesh of a few triangles is one
        /// node, so then there is no call). Return false from this function to halt terminate 
        /// that branch of the traversal, or true to descend into that box's children (boxes or triangles).
        /// NextTriangleF() is called for each triangle.
        /// </summary>
        public class TreeTraversal
        {
            // return false to terminate this branch
            // arguments are box and depth in tree
            public Func<AxisAlignedBox3f, int, bool> NextBoxF = (box,depth) => { return true; };
            // if set, called instead of NextBoxF with the exact (double precision) box
            public Func<AxisAlignedBox3d, int, bool> NextBoxDF = null;

            public Action<int> NextTriangleF = (tID) => { };
        }


        /// <summary>
        /// Hierarchically descend through the tree nodes, calling the TreeTrversal functions at each level
        /// </summary>
        public virtual void DoTraversal(TreeTraversal traversal)
        {
            if (mesh_timestamp != mesh.ShapeTimestamp)
                throw new Exception("DMeshAABBTree3.DoTraversal: mesh has been modified since tree construction");

            tree_traversal(root_index, 0, traversal);
        }

        bool next_box(TreeTraversal traversal, int iBox, int depth)
        {
            return (traversal.NextBoxDF != null) ? traversal.NextBoxDF(get_boxd(iBox), depth) : traversal.NextBoxF(get_box(iBox), depth);
        }

        // traversal implementation. you can override to customize this if necessary.
        protected virtual void tree_traversal(int iBox, int depth, TreeTraversal traversal)
        {
            int idx = box_to_index[iBox];

            if ( idx < triangles_end ) {
                // triange-list case, array is [N t1 t2 ... tN]
                int n = index_list[idx];
                for ( int i = 1; i <= n; ++i ) {
                    int ti = index_list[idx + i];
                    if (TriangleFilterF != null && TriangleFilterF(ti) == false)
                        continue;
                    traversal.NextTriangleF(ti);
                }
            } else {
                int i0 = index_list[idx];
                if ( i0 < 0 ) {
                    // negative index means we only have one 'child' box to descend into
                    i0 = (-i0) - 1;
                    if ( next_box(traversal, i0, depth+1) )
                        tree_traversal(i0, depth+1, traversal);
                } else {
                    // positive index, two sequential child box indices to descend into
                    i0 = i0 - 1;
                    if ( next_box(traversal, i0, depth+1) )
                        tree_traversal(i0, depth+1, traversal);
                    int i1 = index_list[idx + 1] - 1;
                    if ( next_box(traversal, i1, depth+1) )
                        tree_traversal(i1, depth+1, traversal);
                }
            }
        }

        /// <summary>
        /// Zero-allocation value-type visitor interface for <see cref="DoTraversal{TVisitor}"/>.
        /// Mirrors <see cref="TreeTraversal.NextBoxDF"/> and <see cref="TreeTraversal.NextTriangleF"/> in the exact
        /// same traversal order without allocating a TreeTraversal object, closure, or delegates.
        /// </summary>
        internal interface ITreeVisitor
        {
            bool NextBox(ref AxisAlignedBox3d box, int depth);
            void NextTriangle(int tID);
        }

        /// <summary>
        /// Hierarchically descend through the tree nodes using a stack-allocated struct visitor
        /// (exact same order, timestamp check, and TriangleFilterF behavior as DoTraversal(TreeTraversal)).
        /// Note: this non-virtual overload bypasses virtual dispatch on <see cref="DoTraversal(TreeTraversal)"/>;
        /// that is safe because it is internal and only called on internal/library trees that do not override DoTraversal.
        /// </summary>
        internal void DoTraversal<TVisitor>(ref TVisitor visitor) where TVisitor : struct, ITreeVisitor
        {
            if (mesh_timestamp != mesh.ShapeTimestamp)
                throw new Exception("DMeshAABBTree3.DoTraversal: mesh has been modified since tree construction");

            tree_traversal_visitor(root_index, 0, ref visitor);
        }

        void tree_traversal_visitor<TVisitor>(int iBox, int depth, ref TVisitor visitor) where TVisitor : struct, ITreeVisitor
        {
            int idx = box_to_index[iBox];

            if ( idx < triangles_end ) {
                int n = index_list[idx];
                for ( int i = 1; i <= n; ++i ) {
                    int ti = index_list[idx + i];
                    if (TriangleFilterF != null && TriangleFilterF(ti) == false)
                        continue;
                    visitor.NextTriangle(ti);
                }
            } else {
                int i0 = index_list[idx];
                if ( i0 < 0 ) {
                    i0 = (-i0) - 1;
                    AxisAlignedBox3d bx0 = get_boxd(i0);
                    if ( visitor.NextBox(ref bx0, depth + 1) )
                        tree_traversal_visitor(i0, depth + 1, ref visitor);
                } else {
                    i0 = i0 - 1;
                    AxisAlignedBox3d bx0 = get_boxd(i0);
                    if ( visitor.NextBox(ref bx0, depth + 1) )
                        tree_traversal_visitor(i0, depth + 1, ref visitor);
                    int i1 = index_list[idx + 1] - 1;
                    AxisAlignedBox3d bx1 = get_boxd(i1);
                    if ( visitor.NextBox(ref bx1, depth + 1) )
                        tree_traversal_visitor(i1, depth + 1, ref visitor);
                }
            }
        }
        volatile int exact_winding_cache_timestamp = -1;
        volatile int winding_cache_timestamp = -1;
        readonly object winding_cache_lock = new object();









        /*
          *  Fast Mesh Winding Number computation
          */

        /// <summary>
        /// FWN beta parameter - is 2.0 in paper
        /// </summary>
        public double FWNBeta = 2.0;

        /// <summary>
        /// FWN approximation order. can be 1 or 2. 2 is more accurate, obviously.
        /// </summary>
        public int FWNApproxOrder = 2;
        volatile int fast_winding_cache_timestamp = -1;
        readonly object fast_winding_cache_lock = new object();

        // the levels of the tree whose two subtrees build their caches concurrently (2^3 = 8 tasks at most): each
        // subtree writes only the cache entries of its own boxes, its triangle set is its own, and the work per box and
        // the order of its sums are those of the serial build, so the cache is the same bit for bit (0: the plain
        // recursion, the reference of FastWindingParallelBuildTests; any value gives the same cache)
        internal static int FastWindingParallelDepth = 3;
        volatile int fast_winding_bound_cache_timestamp = -1;
        readonly object fast_winding_bound_cache_lock = new object();










        /// <summary>
        /// Total sum of volumes of all boxes in the tree, the root included. Mainly useful to evaluate tree quality.
        /// </summary>
        public double TotalVolume()
        {
            double volSum = 0;
            TreeTraversal t = new TreeTraversal() {
                NextBoxDF = (box, depth) => {
                    volSum += box.Volume;
                    return true;
                }
            };
            DoTraversal(t);
            return volSum + Bounds.Volume;
        }

        /// <summary>
        /// Total sum-of-extents over all boxes in the tree, the root included. Mainly useful to evaluate tree quality.
        /// </summary>
        public double TotalExtentSum()
        {
            double extSum = 0;
            TreeTraversal t = new TreeTraversal() {
                NextBoxDF = (box, depth) => {
                    extSum += box.Extents.LengthL1;
                    return true;
                }
            };
            DoTraversal(t);
            return (mesh.TriangleCount == 0) ? 0 : extSum + Bounds.Extents.LengthL1;
        }


        /// <summary>
        /// Root bounding box of tree (note: tree must be built by calling Build() first!)
        /// </summary>
        public AxisAlignedBox3d Bounds {
            get { return get_boxd(root_index); }
        }



        //
        // Internals - data structures, construction, etc
        //




        // storage for box nodes. 
        //   - box_to_index is a pointer into index_list
        //   - box_centers and box_extents are the centers/extents of the bounding boxes
        protected DVector<int> box_to_index;
        protected DVector<Vector3d> box_centers;
        protected DVector<Vector3d> box_extents;

        // list of indices for a given box. There is *no* marker/sentinel between
        // boxes, you have to get the starting index from box_to_index[]
        //
        // There are three kinds of records:
        //   - if i < triangles_end, then the list is a number of triangles,
        //       stored as [N t1 t2 t3 ... tN]
        //   - if i > triangles_end and index_list[i] < 0, this is a single-child
        //       internal box, with index (-index_list[i])-1     (shift-by-one in case actual value is 0!)
        //   - if i > triangles_end and index_list[i] > 0, this is a two-child
        //       internal box, with indices index_list[i]-1 and index_list[i+1]-1
        protected DVector<int> index_list;

        // index_list[i] for i < triangles_end is a triangle-index list, otherwise box-index pair/single
        protected int triangles_end = -1;

        // box_to_index[root_index] is the root node of the tree
        protected int root_index = -1;








        void build_top_down(bool bSorted)
        {
            // build list of valid triangles & centers. We skip any
            // triangles that have infinite/garbage vertices...
            int i = 0;
            int[] triangles = new int[mesh.TriangleCount];
            Vector3d[] centers = new Vector3d[mesh.TriangleCount];
            foreach ( int ti in mesh.TriangleIndices()) {
                Vector3d centroid = mesh.GetTriCentroid(ti);
                // (each coordinate: the squared length overflowed for finite centroids above about 1e154, and every
                // triangle of such a mesh was skipped)
                bool bInvalid = !(Math.Abs(centroid.x) <= double.MaxValue && Math.Abs(centroid.y) <= double.MaxValue
                    && Math.Abs(centroid.z) <= double.MaxValue);
                if (bInvalid) {
                    // (the sum of three finite corners above about 6e307 overflows: a third of each corner first, which
                    // is not the same double as the sum's third, so only here; before, such triangles were skipped)
                    Index3i f = mesh.GetTriangle(ti);
                    Vector3d a = mesh.GetVertex(f.a), b = mesh.GetVertex(f.b), c = mesh.GetVertex(f.c);
                    double third = 1.0 / 3.0;
                    centroid = new Vector3d(a.x * third + b.x * third + c.x * third, a.y * third + b.y * third + c.y * third,
                        a.z * third + b.z * third + c.z * third);
                    bInvalid = !(Math.Abs(centroid.x) <= double.MaxValue && Math.Abs(centroid.y) <= double.MaxValue
                        && Math.Abs(centroid.z) <= double.MaxValue);
                }
                if (bInvalid == false) {
                    triangles[i] = ti;
                    centers[i] = centroid;
                    i++;
                } // otherwise skip this tri
            }
            // (the triangles kept: before, the skipped ones' slots were split too, as triangle 0 at the origin)
            int count = i;

            boxes_set tris = new boxes_set();
            boxes_set nodes = new boxes_set();
            AxisAlignedBox3d rootBox;
            int leafLimit = Math.Max(TopDownLeafMaxTriCount, 2);    // a set is a leaf if its count is below this; below 2 the split never ends
            int rootnode = (bSorted) ?
                split_tri_set_sorted(triangles, centers, 0, count, 0, leafLimit, tris, nodes, out rootBox)
                : count > 4 * ParallelBuildSet && !BuildOnOneThread ? split_tri_set_parallel(triangles, centers, count, leafLimit, tris, nodes, out rootBox)
                : split_tri_set_midpoint(triangles, centers, 0, count, 0, leafLimit, tris, nodes, out rootBox);

            box_to_index = tris.box_to_index;
            box_centers = tris.box_centers;
            box_extents = tris.box_extents;
            index_list = tris.index_list;
            triangles_end = tris.iIndicesCur;
            int iIndexShift = triangles_end;
            int iBoxShift = tris.iBoxCur;

            int totalBoxes = iBoxShift + nodes.iBoxCur;
            int totalIndices = iIndexShift + nodes.iIndicesCur;
            box_to_index.Reserve(totalBoxes);
            box_centers.Reserve(totalBoxes);
            box_extents.Reserve(totalBoxes);
            index_list.Reserve(totalIndices);

            // ok now append internal node boxes & index ptrs
            for ( i = 0; i < nodes.iBoxCur; ++i ) {
                box_centers.insert(nodes.box_centers[i], iBoxShift + i);
                box_extents.insert(nodes.box_extents[i], iBoxShift + i);
                // internal node indices are shifted
                box_to_index.insert(iIndexShift + nodes.box_to_index[i], iBoxShift + i);
            }

            // now append index list
            for ( i = 0; i < nodes.iIndicesCur; ++i ) {
                int child_box = nodes.index_list[i];
                if ( child_box < 0 ) {        // this is a triangles box
                    child_box = (-child_box) - 1;
                } else {
                    child_box += iBoxShift;
                }
                child_box = child_box + 1;
                index_list.insert(child_box, iIndexShift + i);
            }

            root_index = rootnode + iBoxShift;
        }








        // sorts the set into the two halves of its interval along the axis of this depth, the lower one first, and gives the number of triangles in that one
        static int split_midpoint(int[] triangles, Vector3d[] centers, int iStart, int iCount, int depth)
        {
            //compute interval along an axis and find midpoint
            int axis = depth % 3;
            Interval1d interval = Interval1d.Empty;
            for ( int i = 0; i < iCount; ++i ) 
                interval.Contain(centers[iStart + i][axis]);
            double midpoint = interval.Center;

            int n0;
            // (any spread splits: a spread below an absolute 1e-8 (small meshes, thin sets) made another tree than the same
            // mesh scaled up, and so other tie-breaks in the queries; a midpoint that rounds onto an end is handled below)
            if (interval.a < interval.b) {
                // we have to re-sort the centers & triangles lists so that centers < midpoint
                // are first, so that we can recurse on the two subsets. We walk in from each side,
                // until we find two out-of-order locations, then we swap them.
                int l = 0;
                int r = iCount - 1;
                while (l < r) {
                    // [RMS] is <= right here? if v.axis == midpoint, then this loop
                    //   can get stuck unless one of these has an equality test. But
                    //   I did not think enough about if this is the right thing to do...
                    // (bounded: when the extremes are adjacent doubles, the midpoint can round to the larger one, so
                    // every center is <= midpoint; the scan ran past the set, into the other sets or out of the array)
                    while (l < iCount && centers[iStart + l][axis] <= midpoint)
                        l++;
                    // (r >= 0 bounds the scan when every center is above the midpoint: that needs a midpoint of -infinity,
                    // which the sum of two finite centers of about -MaxValue gives, since the overflow fallback of the
                    // centroids can return finite centers up to MaxValue; then n0 is 0 and the half and half rule below applies)
                    while (r >= 0 && centers[iStart + r][axis] > midpoint)
                        r--;
                    if (l >= r)
                        break;      //done!
                    //swap
                    Vector3d tmpc = centers[iStart + l]; centers[iStart + l] = centers[iStart + r];  centers[iStart + r] = tmpc;
                    int tmpt = triangles[iStart + l]; triangles[iStart + l] = triangles[iStart + r]; triangles[iStart + r] = tmpt;
                }

                n0 = l;
                // a side left empty (every center on one side of the rounded midpoint): half and half, as for a
                // near-empty interval (before, the same set recursed with the next axis, without end on all three:
                // a stack overflow)
                if (n0 < 1 || n0 >= iCount)
                    n0 = iCount / 2;
            } else {
                // interval is near-empty, so no point trying to do sorting, just split half and half
                n0 = iCount / 2;
            }
            return n0;
        }

        int split_tri_set_midpoint(int[] triangles, Vector3d[] centers, int iStart, int iCount, int depth, int minTriCount,
            boxes_set tris, boxes_set nodes, out AxisAlignedBox3d box)
        {
            box = AxisAlignedBox3d.Empty;
            int iBox = -1;

            if ( iCount < minTriCount ) {
                // append new triangles box
                iBox = tris.iBoxCur++;
                tris.box_to_index.insert(tris.iIndicesCur, iBox);

                tris.index_list.insert(iCount, tris.iIndicesCur++);
                for (int i = 0; i < iCount; ++i) {
                    tris.index_list.insert(triangles[iStart+i], tris.iIndicesCur++);
                    box.Contain(mesh.GetTriBounds(triangles[iStart + i]));
                }

                tris.box_centers.insert(box.Center, iBox);
                tris.box_extents.insert(box.Extents, iBox);
                
                return -(iBox+1);
            }

            int n0 = split_midpoint(triangles, centers, iStart, iCount, depth), n1 = iCount - n0;

            // create child boxes
            AxisAlignedBox3d box1;
            int child0 = split_tri_set_midpoint(triangles, centers, iStart, n0, depth + 1, minTriCount, tris, nodes, out box);
            int child1 = split_tri_set_midpoint(triangles, centers, iStart+n0, n1, depth + 1, minTriCount, tris, nodes, out box1);
            box.Contain(box1);

            // append new box
            iBox = nodes.iBoxCur++;
            nodes.box_to_index.insert(nodes.iIndicesCur, iBox);

            nodes.index_list.insert(child0, nodes.iIndicesCur++);
            nodes.index_list.insert(child1, nodes.iIndicesCur++);

            nodes.box_centers.insert(box.Center, iBox);
            nodes.box_extents.insert(box.Extents, iBox);

            return iBox;
        }


        // Boxes are stored in double precision: with float boxes, meshes far from the origin (eg UTM
        // coordinates, where float resolution is ~0.5m) had boxes that did not contain their triangles,
        // so ray casts and nearest-point queries missed them.
        // The padding of every box (stored boxes are tight; queries use them padded by this, so the rounding of c +- e
        // can never make a box miss a triangle). It is proportional to the larger of the size of the mesh and its
        // distance from the origin, 2^-40 of it (thousands of units in the last place), so that scaling a mesh by a
        // power of two scales the padding exactly and a query gives the same answer bit for bit: a fixed padding
        // (50 * Epsilonf) changed the order in which the boxes of a nearest-point query are visited, and with it the
        // triangle that wins a tie. It also stays far below the detail of the mesh (a padding of a fraction of the
        // size would make the boxes of a fine part of a large scene overlap, and the queries slow). Coordinates so
        // large that their sum overflows get the fixed padding (too small there, as before).
        double box_eps = 50.0 * MathUtil.Epsilonf;

        // the padding for a root box with this center and half extents (see box_eps)
        internal static double ComputeBoxPadding(Vector3d rootCenter, Vector3d rootExtent)
        {
            double size = 2 * Math.Max(rootExtent.x, Math.Max(rootExtent.y, rootExtent.z));
            double far = Math.Max(Math.Abs(rootCenter.x) + rootExtent.x, Math.Max(Math.Abs(rootCenter.y) + rootExtent.y, Math.Abs(rootCenter.z) + rootExtent.z));
            double m = Math.Max(size, far);
            if (!(m < double.MaxValue) || !(m > 0))
                return 50.0 * MathUtil.Epsilonf;
            return m * 9.0949470177292824e-13;      // 2^-40
        }

        // float box for the public TreeTraversal.NextBoxF; rounded outwards so it contains the double box
        AxisAlignedBox3f get_box(int iBox)
        {
            AxisAlignedBox3d b = get_boxd(iBox);
            return new AxisAlignedBox3f(
                new Vector3f(round_down(b.Min.x), round_down(b.Min.y), round_down(b.Min.z)),
                new Vector3f(round_up(b.Max.x), round_up(b.Max.y), round_up(b.Max.z)));
        }
        // (a finite double beyond the float range converts to the infinity on its own side; the bound on the other side is then +-float.MaxValue, not the infinity)
        internal static float round_down(double v)
        {
            float f = (float)v;
            if (f <= v) return f;
            return float.IsPositiveInfinity(f) ? float.MaxValue : next_float(f, -1);
        }
        internal static float round_up(double v)
        {
            float f = (float)v;
            if (f >= v) return f;
            return float.IsNegativeInfinity(f) ? -float.MaxValue : next_float(f, 1);
        }
        // The bits are read and written in place: BitConverter.GetBytes allocated two arrays per call (up to about 200 B per
        // box of a NextBoxF traversal), and BitConverter.SingleToInt32Bits does not exist on netstandard2.0.
        internal static unsafe float next_float(float f, int dir)
        {
            if (float.IsNaN(f) || float.IsInfinity(f)) return f;
            if (f == 0) return dir * float.Epsilon;
            int bits = *(int*)&f;
            bits += ((f > 0) == (dir > 0)) ? 1 : -1;
            return *(float*)&bits;
        }
        AxisAlignedBox3d get_boxd(int iBox)
        {
            Vector3d c = box_centers[iBox];
            Vector3d e = box_extents[iBox];
            return new AxisAlignedBox3d(ref c, e.x + box_eps, e.y + box_eps, e.z + box_eps);
        }
        AxisAlignedBox3d get_boxd(int iBox, Func<Vector3d, Vector3d> TransformF)
        {
            if (TransformF != null) {
                AxisAlignedBox3d box = get_boxd(iBox);
                return BoundsUtil.Bounds(ref box, TransformF);
            } else {
                return get_boxd(iBox);
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        double box_ray_intersect_t(int iBox, Ray3d ray)
        {
#if NET5_0_OR_GREATER
            Vector3d c = Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(box_centers.RawBuffer), (nint)iBox);
            Vector3d e = Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(box_extents.RawBuffer), (nint)iBox);
#else
            Vector3d c = box_centers[iBox];
            Vector3d e = box_extents[iBox];
#endif
            AxisAlignedBox3d box = new AxisAlignedBox3d(ref c, e.x + box_eps, e.y + box_eps, e.z + box_eps);

            double ray_t;
            // (a culling test: the conservative form never misses a box that the exact test hits, and makes no exact computation)
            if (IntrExactBox3.RayAabbMay(ref ray.Origin, ref ray.Direction, ref box, 0, out ray_t)) {
                return ray_t;
            } else {
                return double.PositiveInfinity;     // (a miss: farther than any limit, double.MaxValue included)
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        bool box_box_intersect(int iBox, ref AxisAlignedBox3d testBox)
        {
#if NET5_0_OR_GREATER
            Vector3d c = Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(box_centers.RawBuffer), (nint)iBox);
            Vector3d e = Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(box_extents.RawBuffer), (nint)iBox);
#else
            Vector3d c = box_centers[iBox];
            Vector3d e = box_extents[iBox];
#endif
            AxisAlignedBox3d box = new AxisAlignedBox3d(ref c, e.x + box_eps, e.y + box_eps, e.z + box_eps);

            return box.Intersects(testBox);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        double box_box_distsqr(int iBox, ref AxisAlignedBox3d testBox)
        {
#if NET5_0_OR_GREATER
            Vector3d c = Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(box_centers.RawBuffer), (nint)iBox);
            Vector3d e = Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(box_extents.RawBuffer), (nint)iBox);
#else
            Vector3d c = box_centers[iBox];
            Vector3d e = box_extents[iBox];
#endif
            AxisAlignedBox3d box = new AxisAlignedBox3d(ref c, e.x + box_eps, e.y + box_eps, e.z + box_eps);
            return box.DistanceSquared(ref testBox);
        }


        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        double box_distance_sqr(int iBox, Vector3d p)
        {
#if NET5_0_OR_GREATER
            Vector3d c = Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(box_centers.RawBuffer), (nint)iBox);
            Vector3d e = Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(box_extents.RawBuffer), (nint)iBox);
#else
            Vector3d c = box_centers[iBox];
            Vector3d e = box_extents[iBox];
#endif
            AxisAlignedBox3d box = new AxisAlignedBox3d(ref c, e.x + box_eps, e.y + box_eps, e.z + box_eps);

            return box.DistanceSquared(p);
        }


        // the stored (tight) box, without box_eps: the gate of the far-field expansion in branch_fast_winding_num. The
        // padding (2^-40 of the mesh's distance from the origin) is there so that queries never miss a triangle; here it
        // only decides whether the expansion of a box may be used, which its centre and radius decide already: R is the
        // largest distance from the stored centre (whatever its rounding) to a vertex, so the tight box lies in the cube of half size R around it
        // and every point of it is within sqrt(3) R; with FWNBeta >= sqrt(3) (default 2) a point at more than FWNBeta R
        // is outside the tight box, up to the rounding of the stored box (the margin (2 - sqrt(3)) R = 0.27 R absorbs it).
        // For a smaller FWNBeta the test still matters, and the padded box is used as before. Padded, the boxes of a small
        // part far from the origin (a part of size 1 at 1e12: a padding of 1.8) contained the queries near them, and
        // the expansion was not used (#693).
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        bool box_contains_unpadded(int iBox, Vector3d p)
        {
#if NET5_0_OR_GREATER
            Vector3d c = Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(box_centers.RawBuffer), (nint)iBox);
            Vector3d e = Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(box_extents.RawBuffer), (nint)iBox);
#else
            Vector3d c = box_centers[iBox];
            Vector3d e = box_extents[iBox];
#endif
            AxisAlignedBox3d box = new AxisAlignedBox3d(ref c, e.x, e.y, e.z);
            return box.Contains(p);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        protected bool box_contains(int iBox, Vector3d p)
        {
#if NET5_0_OR_GREATER
            Vector3d c = Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(box_centers.RawBuffer), (nint)iBox);
            Vector3d e = Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(box_extents.RawBuffer), (nint)iBox);
#else
            Vector3d c = box_centers[iBox];
            Vector3d e = box_extents[iBox];
#endif
            AxisAlignedBox3d box = new AxisAlignedBox3d(ref c, e.x + box_eps, e.y + box_eps, e.z + box_eps);
            return box.Contains(p);
        }


        double combined_box_volume(int b0, int b1)
        {
            Vector3d c0 = box_centers[b0];
            Vector3d e0 = box_extents[b0];
            Vector3d c1 = box_centers[b1];
            Vector3d e1 = box_extents[b1];
            double minx = Math.Min(c0.x - e0.x, c1.x - e1.x);
            double maxx = Math.Max(c0.x + e0.x, c1.x + e1.x);
            double miny = Math.Min(c0.y - e0.y, c1.y - e1.y);
            double maxy = Math.Max(c0.y + e0.y, c1.y + e1.y);
            double minz = Math.Min(c0.z - e0.z, c1.z - e1.z);
            double maxz = Math.Max(c0.z + e0.z, c1.z + e1.z);
            return (maxx - minx) * (maxy - miny) * (maxz - minz);
        }



        // 1) make sure we can reach every tri in mesh through tree (also demo of how to traverse tree...)
        // 2) make sure that triangles are contained in parent boxes
        public void TestCoverage()
        {
            int[] tri_counts = new int[mesh.MaxTriangleID];
            Array.Clear(tri_counts, 0, tri_counts.Length);
            int[] parent_indices = new int[box_to_index.Length];
            Array.Clear(parent_indices, 0, parent_indices.Length);

            test_coverage(tri_counts, parent_indices, root_index);

            foreach (int ti in mesh.TriangleIndices())
                if (tri_counts[ti] != 1)
                    Util.gBreakToDebugger();
        }

        // accumulate triangle counts and track each box-parent index. 
        // also checks that triangles are contained in boxes
        private void test_coverage(int[] tri_counts, int[] parent_indices, int iBox)
        {
            int idx = box_to_index[iBox];

            debug_check_child_tris_in_box(iBox);

            if ( idx < triangles_end ) {
                // triange-list case, array is [N t1 t2 ... tN]
                int n = index_list[idx];
                AxisAlignedBox3d box = get_boxd(iBox);
                for ( int i = 1; i <= n; ++i ) {
                    int ti = index_list[idx + i];
                    tri_counts[ti]++;

                    Index3i tv = mesh.GetTriangle(ti);
                    for ( int j = 0; j < 3; ++j ) {
                        Vector3d v = mesh.GetVertex(tv[j]);
                        if (!box.Contains(v))
                            Util.gBreakToDebugger();
                    }
                }

            } else {
                int i0 = index_list[idx];
                if ( i0 < 0 ) {
                    // negative index means we only have one 'child' box to descend into
                    i0 = (-i0) - 1;
                    parent_indices[i0] = iBox;
                    test_coverage(tri_counts, parent_indices, i0);
                } else {
                    // positive index, two sequential child box indices to descend into
                    i0 = i0 - 1;
                    parent_indices[i0] = iBox;
                    test_coverage(tri_counts, parent_indices, i0);
                    int i1 = index_list[idx + 1];
                    i1 = i1 - 1;
                    parent_indices[i1] = iBox;
                    test_coverage(tri_counts, parent_indices, i1);
                }
            }
        }

        // do full tree traversal below iBox to make sure that all child triangles are contained
        void debug_check_child_tris_in_box(int iBox)
        {
            AxisAlignedBox3d box = get_boxd(iBox);
            TreeTraversal t = new TreeTraversal() {
                NextTriangleF = (tID) => {
                    Index3i tv = mesh.GetTriangle(tID);
                    for (int j = 0; j < 3; ++j) {
                        Vector3d v = mesh.GetVertex(tv[j]);
                        if (box.Contains(v) == false)
                            Util.gBreakToDebugger();
                    }
                }
            };
            tree_traversal(iBox, 0, t);
        }



    }
}
