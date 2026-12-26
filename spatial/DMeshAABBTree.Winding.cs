using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using System.Diagnostics;

// Box tree: the winding number, exact through the cache or by the hierarchy of boundary edges
namespace g3
{
    public partial class DMeshAABBTree3
    {
        /*
         *  Hierarchical Mesh Winding Number computation
         */


        // may a caller take GetExactWindingCache() instead of WindingNumber(p)? Not for a subclass (it can override WindingNumber), and
        // not with a TriangleFilterF (the cache holds the whole mesh)
        internal bool WindingNumberIsExactCache {
            get { return GetType() == typeof(DMeshAABBTree3) && ForceLegacyWindingCache == false && TriangleFilterF == null; }
        }

        // the winding number of the triangles that pass TriangleFilterF: their solid angles, added up in the order of their IDs
        double filtered_winding_number(Vector3d p, Func<int, bool> filter)
        {
            if (p.IsFinite == false)
                return 0;
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            double sum = 0;
            int NT = mesh.MaxTriangleID;
            for (int tid = 0; tid < NT; ++tid) {
                if (mesh.IsTriangle(tid) == false || filter(tid) == false)
                    continue;
                mesh.GetTriVertices(tid, ref a, ref b, ref c);
                if (a.IsFinite == false || b.IsFinite == false || c.IsFinite == false)
                    continue;       // (as without a filter)
                sum += ExactWindingCache.TriangleTerm(a, b, c, p);
            }
            return sum;
        }

        // test / benchmark hook: run the legacy Jacobson hierarchical WindingCache instead of ExactWindingCache
        internal bool ForceLegacyWindingCache;

        volatile ExactWindingCache exact_winding_cache;

        /// <summary>
        /// Thread-safe lazy access to the exact ray-plus-boundary generalized winding cache (Antipodal / FEWN).
        /// </summary>
        internal ExactWindingCache GetExactWindingCache()
        {
            int stamp = mesh.ShapeTimestamp;
            if (mesh_timestamp != stamp)
                throw new Exception("DMeshAABBTree3.WindingNumber: mesh has been modified since tree construction");
            if (exact_winding_cache_timestamp == stamp) {
                ExactWindingCache cached = exact_winding_cache;
                if (cached != null)
                    return cached;
            }
            lock (winding_cache_lock) {
                if (exact_winding_cache_timestamp != stamp || exact_winding_cache == null) {
                    ExactWindingCache built = ExactWindingCache.Build(mesh, box_to_index, index_list, triangles_end, root_index, box_centers.size);
                    exact_winding_cache = built;
                    exact_winding_cache_timestamp = stamp;
                    return built;
                }
                return exact_winding_cache;
            }
        }

        /// <summary>
        /// Evaluate the generalized winding number of the mesh at point p (exact sum of triangle solid angles / 4pi).
        /// For a closed mesh with outward-facing normals this is 1 inside, 0 outside (-1 inside for an
        /// inside-out mesh, and n inside n nested shells). For open meshes it varies smoothly, and
        /// WindingNumber &gt; 0.5 is a robust inside test.
        ///
        /// Uses an exact +x ray-crossing count (symbolically perturbed via ExactPredicates) plus the coupled
        /// Antipodal / FEWN exterior-edge boundary sum (Martens, Trettner, Bessmeltsev 2026; Xie, Hafner, Wojtan
        /// 2026), falling back to the direct solid-angle sum on disconnected triangle soups (|∂M| &gt;= F).
        /// On closed meshes (|∂M| = 0) this returns the exact integer winding number from a single O(log F) ray.
        /// A point exactly on a triangle of the mesh has the principal value: the mean of the two sides (the limit of the average
        /// over a small sphere), independent of the coordinate axes. On a flat face of a closed mesh it is
        /// exactly n + 1/2 (inside a triangle and on inner edges and vertices; so w &gt; 0.5 is false there), on a crease or a corner
        /// the dihedral or solid-angle fraction (0.25 on a cube edge, 0.125 at its corner; 0.75 on a reflex edge), rounded within the
        /// bound of the edge angles; a flat sheet or a single triangle has 0 on it. However many planes of other bodies pass through a flat face point, the value is exactly n + 1/2. The value on the surface is independent of the order of the triangles and of the order of their corners bit for bit, also on creases, corners, cone apexes and open meshes, except on a disconnected triangle soup (|∂M| &gt;= F), where the direct solid-angle sum runs in the tree's triangle order, which depends on the input order (the triangles through the point are summed in a canonical order, grouped by the exact direction of their normal, O(n log n) for n triangles through the point), so a threshold exactly at such a value gives the same answer for every input order, and the same bits at every power-of-two scale, also across extreme exponents.
        /// The cache is built on first use (under a lock), so this can be called from multiple threads.
        /// With a TriangleFilterF this is the rounded sum of the solid angles of the triangles that pass it (slow on a large mesh,
        /// see there), and none of the exact values above is promised.
        /// </summary>
        public virtual double WindingNumber(Vector3d p)
        {
            if (mesh_timestamp != mesh.ShapeTimestamp)
                throw new Exception("DMeshAABBTree3.WindingNumber: mesh has been modified since tree construction");

            Func<int, bool> filter = TriangleFilterF;
            if (filter != null)
                return filtered_winding_number(p, filter);
            if (ForceLegacyWindingCache == false)
                return GetExactWindingCache().Evaluate(p);

            // legacy hierarchical WindingCache (retained for protected API compatibility and A/B benchmarks)
            if (WindingCache == null || winding_cache_timestamp != mesh.ShapeTimestamp) {
                lock (winding_cache_lock) {
                    if (WindingCache == null || winding_cache_timestamp != mesh.ShapeTimestamp) {
                        build_winding_cache();
                        winding_cache_timestamp = mesh.ShapeTimestamp;
                    }
                }
            }

            double sum = branch_winding_num(root_index, p);
            return sum / (4.0 * Math.PI);
        }

        // evaluate winding number contribution for all triangles below iBox
        protected double branch_winding_num(int iBox, Vector3d p)
        {
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            double branch_sum = 0;

            int idx = box_to_index[iBox];
            if (idx < triangles_end) {            // triange-list case, array is [N t1 t2 ... tN]
                int num_tris = index_list[idx];
                for (int i = 1; i <= num_tris; ++i) {
                    int ti = index_list[idx + i];
                    mesh.GetTriVertices(ti, ref a, ref b, ref c);
                    branch_sum += MathUtil.TriSolidAngle(a, b, c, ref p);
                }

            } else {                                // internal node, either 1 or 2 child boxes
                int iChild1 = index_list[idx];
                if (iChild1 < 0) {                 // 1 child, descend if nearer than cur min-dist
                    iChild1 = (-iChild1) - 1;

                    // if we have winding cache, we can more efficiently compute contribution of all triangles
                    // below this box. Otherwise, recursively descend tree.
                    bool contained = box_contains(iChild1, p);
                    if (contained == false && WindingCache.ContainsKey(iChild1))
                        branch_sum += evaluate_box_winding_cache(iChild1, p);
                    else
                        branch_sum += branch_winding_num(iChild1, p);

                } else {                            // 2 children, descend closest first
                    iChild1 = iChild1 - 1;
                    int iChild2 = index_list[idx + 1] - 1;

                    bool contained1 = box_contains(iChild1, p);
                    if (contained1 == false && WindingCache.ContainsKey(iChild1))
                        branch_sum += evaluate_box_winding_cache(iChild1, p);
                    else
                        branch_sum += branch_winding_num(iChild1, p);

                    bool contained2 = box_contains(iChild2, p);
                    if (contained2 == false && WindingCache.ContainsKey(iChild2))
                        branch_sum += evaluate_box_winding_cache(iChild2, p);
                    else
                        branch_sum += branch_winding_num(iChild2, p);
                }
            }

            return branch_sum;
        }


        Dictionary<int, List<int>> WindingCache;

        protected void build_winding_cache()
        {
            // The basic strategy to build the winding cache is to descend the tree until we hit a node with N
            // triangles below it, then build a cache for those triangles. We also (currently) build all caches
            // above such a node, because it makes a big speed difference. Changing this threshold does not appear
            // to make a big difference in query speed, but it does affect the build time and memory usage.
            // If the mesh is large, we can use larger caches, but on a small mesh it may result in
            // not actually getting that many caches, which is les compute-efficient. 
            // So, we step up as the threshold the mesh gets larger.
            // [TODO] profile this? would be nice to have a functional relationship, but it is not linear...
            int WINDING_CACHE_THRESH = 100;
            if (Mesh.TriangleCount > 250000)
                WINDING_CACHE_THRESH = 500;
            if (Mesh.TriangleCount > 1000000)
                WINDING_CACHE_THRESH = 1000;

            WindingCache = new Dictionary<int, List<int>>();
            HashSet<int> root_hash;
            build_winding_cache(root_index, 0, WINDING_CACHE_THRESH, out root_hash);

            // [RMS] some debugging info
            //int cache_count = 0;
            //foreach (var value in WindingCache.Values)
            //    cache_count += value.Count;
            //System.Console.WriteLine("total cached kb: {0}  tricount {1} caches {2} boxes {3}  ", cache_count*sizeof(int)/1024, Mesh.TriangleCount, WindingCache.Count, box_centers.size);
        }
        protected int build_winding_cache(int iBox, int depth, int tri_count_thresh, out HashSet<int> tri_hash)
        {
            tri_hash = null;

            int idx = box_to_index[iBox];
            if (idx < triangles_end) {            // triange-list case, array is [N t1 t2 ... tN]
                int num_tris = index_list[idx];
                return num_tris;

            } else {                                // internal node, either 1 or 2 child boxes
                int iChild1 = index_list[idx];
                if (iChild1 < 0) {                 // 1 child, descend if nearer than cur min-dist
                    iChild1 = (-iChild1) - 1;
                    int num_child_tris = build_winding_cache(iChild1, depth+1, tri_count_thresh, out tri_hash);

                    // if count in child is large enough, we already built a cache at lower node
                    return num_child_tris;

                } else {                            // 2 children, descend closest first
                    iChild1 = iChild1 - 1;
                    int iChild2 = index_list[idx + 1] - 1;

                    // let each child build its own cache if it wants. If so, it will return the
                    // list of its child tris
                    HashSet<int> child2_hash;
                    int num_tris_1 = build_winding_cache(iChild1, depth+1, tri_count_thresh, out tri_hash);
                    int num_tris_2 = build_winding_cache(iChild2, depth+1, tri_count_thresh, out child2_hash);
                    bool build_cache = (num_tris_1 + num_tris_2 > tri_count_thresh);

                    if (depth == 0)
                        return num_tris_1 + num_tris_2;  // cannot build cache at level 0...

                    // collect up the triangles we need. there are various cases depending on what children already did
                    if ( tri_hash != null || child2_hash != null || build_cache ) {
                        if ( tri_hash == null && child2_hash != null ) {
                            collect_triangles(iChild1, child2_hash);
                            tri_hash = child2_hash;
                        } else {
                            if (tri_hash == null) {
                                tri_hash = new HashSet<int>();
                                collect_triangles(iChild1, tri_hash);
                            }
                            if (child2_hash == null)
                                collect_triangles(iChild2, tri_hash);
                            else
                                tri_hash.UnionWith(child2_hash);
                        }
                    }
                    if ( build_cache )
                        make_box_winding_cache(iBox, tri_hash);

                    return (num_tris_1 + num_tris_2);
                }
            }
        }

        /// collect all triangles under iBox, find open edges [a,b],
        /// and add them all to a list associated with iBox.
        /// An edge between two triangles that run along it in the same direction (inconsistent orientation)
        /// is part of the boundary of the patch too, twice; without it the winding number is wrong.
        protected void make_box_winding_cache(int iBox, HashSet<int> triangles)
        {
            Util.gDevAssert(WindingCache.ContainsKey(iBox) == false);

            List<int> edges = new List<int>();
            foreach ( int tid in triangles ) {
                Index3i tri = Mesh.GetTriangle(tid);
                Index3i nbr_tris = Mesh.GetTriNeighbourTris(tid);
                for ( int j = 0; j < 3; ++j) {
                    int a = tri[j], b = tri[(j + 1) % 3];
                    bool open = nbr_tris[j] == DMesh3.InvalidID || triangles.Contains(nbr_tris[j]) == false
                        || IndexUtil.find_tri_ordered_edge(a, b, Mesh.GetTriangle(nbr_tris[j])) >= 0;
                    if ( open ) {
                        edges.Add(b);
                        edges.Add(a);
                    }
                }
            }
            WindingCache[iBox] = edges;
        }

        // evaluate the winding cache for iBox
        protected double evaluate_box_winding_cache(int iBox, Vector3d p)
        {
            List<int> boxcache = WindingCache[iBox];
            int N = boxcache.Count / 2;
            // evaluate winding calc over arbitrary triangle fan that "closes" 
            // the open mesh below this box. 
            Vector3d c = box_centers[iBox];
            double cluster_sum = 0;
            for (int i = 0; i < N; ++i) {
                Vector3d a = Mesh.GetVertex(boxcache[2 * i]);
                Vector3d b = Mesh.GetVertex(boxcache[2 * i + 1]);
                cluster_sum += MathUtil.TriSolidAngle(a, b, c, ref p);
            }
            // contribution of open mesh is -sum over fan
            return -cluster_sum;
        }


        // collect all the triangles below iBox in a hash
        protected void collect_triangles(int iBox, HashSet<int> triangles)
        {
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {            // triange-list case, array is [N t1 t2 ... tN]
                int num_tris = index_list[idx];
                for (int i = 1; i <= num_tris; ++i)
                    triangles.Add(index_list[idx + i]);
            } else {
                int iChild1 = index_list[idx];
                if (iChild1 < 0) {                 // 1 child, descend if nearer than cur min-dist
                    collect_triangles((-iChild1) - 1, triangles);
                } else {                           // 2 children, descend closest first
                    collect_triangles(iChild1 - 1, triangles);
                    collect_triangles(index_list[idx + 1] - 1, triangles);
                }
            }
        }

        // the triangles below iBox appended to the list, in tree order (each triangle is in exactly one leaf)
        protected void collect_triangles(int iBox, List<int> triangles)
        {
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {            // triange-list case, array is [N t1 t2 ... tN]
                int num_tris = index_list[idx];
                for (int i = 1; i <= num_tris; ++i)
                    triangles.Add(index_list[idx + i]);
            } else {
                int iChild1 = index_list[idx];
                if (iChild1 < 0) {
                    collect_triangles((-iChild1) - 1, triangles);
                } else {
                    collect_triangles(iChild1 - 1, triangles);
                    collect_triangles(index_list[idx + 1] - 1, triangles);
                }
            }
        }
    }
}
