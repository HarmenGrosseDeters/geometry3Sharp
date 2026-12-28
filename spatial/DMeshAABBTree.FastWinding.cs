using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using System.Diagnostics;

// Box tree: the fast winding number and the building of its expansions
namespace g3
{
    public partial class DMeshAABBTree3
    {
        /// <summary>
        /// Fast approximation of the winding number at p using far-field (dipole) approximations
        /// (Barill et al. 2018, Fast Winding Numbers). Same conventions as WindingNumber(p) (1 inside,
        /// 0 outside for a closed outward-oriented mesh), but the result is approximate (errors of a few
        /// percent up to about 0.1 are normal); accuracy is controlled by FWNBeta and FWNApproxOrder. The cache is built on the first call
        /// (thread-safe). Much faster than WindingNumber for many queries on large meshes. Scale-free: the expansion of a box
        /// is used by its centre and radius only (no absolute tolerance), so scaling the mesh and p by a power of two gives
        /// the same value bit for bit, also for tiny parts or parts far from the origin, as long as the areas (squares of the
        /// edge lengths) and the terms of the expansion (up to the fifth power of the distance) stay in the normal range:
        /// part sizes and query distances between about 2^-200 (6e-61) and 2^200. Outside that the expansion of a box is
        /// not used where its fifth power of the distance leaves the normal range (exact sums: right, but slow), and the
        /// cache's own sums can lose the last bits.
        /// With a TriangleFilterF this is the same sum as WindingNumber (slow on a large mesh, see there).
        /// </summary>
        public virtual double FastWindingNumber(Vector3d p)
        {
            if (mesh_timestamp != mesh.ShapeTimestamp)
                throw new Exception("DMeshAABBTree3.FastWindingNumber: mesh has been modified since tree construction");
            Func<int, bool> filter = TriangleFilterF;
            if (filter != null)
                return filtered_winding_number(p, filter);

            // the cache is built on first use, possibly by several threads at once, so build it under a
            // lock; the timestamp is set (volatile) only once the cache is complete
            if (FastWindingCache == null || fast_winding_cache_timestamp != mesh.ShapeTimestamp) {
                lock (fast_winding_cache_lock) {
                    if (FastWindingCache == null || fast_winding_cache_timestamp != mesh.ShapeTimestamp) {
                        build_fast_winding_cache();
                        fast_winding_cache_timestamp = mesh.ShapeTimestamp;
                    }
                }
            }

            // (the flat traversal makes the same decisions and sums the same terms in the same order as branch_fast_winding_num:
            // the value is the same bit for bit; FastWindingForceScalar takes the reference path. Its boxes are padded or not
            // as FWNBeta asked when the cache was built: after a change of FWNBeta across sqrt(3) the reference path runs)
            double sum = (fast_winding_flat != null && FastWindingForceScalar == false && fast_winding_flat_padded == fast_winding_pads_boxes())
                ? flat_fast_winding_num(root_index, ref p)
                : branch_fast_winding_num(root_index, p);
            return sum;
        }

        // evaluate winding number contribution for all triangles below iBox
        protected double branch_fast_winding_num(int iBox, Vector3d p)
        {
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            double branch_sum = 0;

            int idx = box_to_index[iBox];
            if (idx < triangles_end) {            // triange-list case, array is [N t1 t2 ... tN]
                add_leaf_terms(iBox, index_list[idx], ref p, ref branch_sum);

            } else {                                // internal node, either 1 or 2 child boxes
                int iChild1 = index_list[idx];
                if (iChild1 < 0) {                 // 1 child, descend if nearer than cur min-dist
                    iChild1 = (-iChild1) - 1;

                    // if we have winding cache, we can more efficiently compute contribution of all triangles
                    // below this box. Otherwise, recursively descend tree.
                    if (use_fast_winding_expansion(iChild1, ref p))
                        branch_sum += evaluate_box_fast_winding_cache(iChild1, ref p);
                    else
                        branch_sum += branch_fast_winding_num(iChild1, p);

                } else {                            // 2 children, descend closest first
                    iChild1 = iChild1 - 1;
                    int iChild2 = index_list[idx + 1] - 1;

                    if (use_fast_winding_expansion(iChild1, ref p))
                        branch_sum += evaluate_box_fast_winding_cache(iChild1, ref p);
                    else
                        branch_sum += branch_fast_winding_num(iChild1, p);

                    if (use_fast_winding_expansion(iChild2, ref p))
                        branch_sum += evaluate_box_fast_winding_cache(iChild2, ref p);
                    else
                        branch_sum += branch_fast_winding_num(iChild2, p);
                }
            }

            return branch_sum;
        }

        // the gate of the far-field expansion of a child box (branch_fast_winding_num and the test hook below)
        // (with FWNBeta below sqrt(3) the padded box as before: there the box test still matters, and the padding keeps a
        // point on a triangle inside the boxes above it under rounding, as callers that subtract the exact terms of the
        // triangles a point lies on rely on, eg ExactMeshBoolean.front_generalized_winding; from sqrt(3) on the centre and
        // radius exclude those boxes already, see box_contains_unpadded)
        bool fast_winding_pads_boxes() => !(FWNBeta >= 1.7320508075688772);
        bool use_fast_winding_expansion(int iBox, ref Vector3d p)
        {
            bool contained = fast_winding_pads_boxes() ? box_contains(iBox, p) : box_contains_unpadded(iBox, p);
            return contained == false && can_use_fast_winding_cache(iBox, ref p);
        }

        /// <summary> Test hook: the number of triangles FastWindingNumber(p) sums exactly (the rest by expansions); the cache must have been built by a FastWindingNumber call. </summary>
        internal int FastWindingExactTriangleCount(Vector3d p)
        {
            return fast_winding_exact(root_index, ref p, null);
        }
        /// <summary> Test hook: the triangles FastWindingNumber(p) sums exactly, added to into (as FastWindingExactTriangleCount). </summary>
        internal void FastWindingExactTriangles(Vector3d p, List<int> into)
        {
            fast_winding_exact(root_index, ref p, into);
        }
        /// <summary>
        /// The two parts of FastWindingNumber(p): the sum of the expansions, and the triangles that it sums exactly, added to near. The cache must have been built by a FastWindingNumber call.
        /// </summary>
        internal double FastWindingFar(Vector3d p, List<int> near)
        {
            return fast_winding_far(root_index, ref p, near);
        }
        double fast_winding_far(int iBox, ref Vector3d p, List<int> near)
        {
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {
                for (int i = 1, n = index_list[idx]; i <= n; ++i)
                    near.Add(index_list[idx + i]);
                return 0;
            }
            int first = index_list[idx];
            if (first < 0)
                return fast_winding_far_child((-first) - 1, ref p, near);
            return fast_winding_far_child(first - 1, ref p, near) + fast_winding_far_child(index_list[idx + 1] - 1, ref p, near);
        }
        double fast_winding_far_child(int iBox, ref Vector3d p, List<int> near)
        {
            return use_fast_winding_expansion(iBox, ref p) ? evaluate_box_fast_winding_cache(iBox, ref p) : fast_winding_far(iBox, ref p, near);
        }
        int fast_winding_exact(int iBox, ref Vector3d p, List<int> into)
        {
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {
                int n = index_list[idx];
                if (into != null)
                    for (int i = 1; i <= n; ++i)
                        into.Add(index_list[idx + i]);
                return n;
            }
            int iChild1 = index_list[idx], count = 0;
            if (iChild1 < 0) {
                iChild1 = (-iChild1) - 1;
                if (use_fast_winding_expansion(iChild1, ref p) == false)
                    count += fast_winding_exact(iChild1, ref p, into);
            } else {
                iChild1 = iChild1 - 1;
                int iChild2 = index_list[idx + 1] - 1;
                if (use_fast_winding_expansion(iChild1, ref p) == false)
                    count += fast_winding_exact(iChild1, ref p, into);
                if (use_fast_winding_expansion(iChild2, ref p) == false)
                    count += fast_winding_exact(iChild2, ref p, into);
            }
            return count;
        }


        // adds the exact terms of the triangles of a leaf to sum, one after the other in the order of index_list
        void add_leaf_terms(int iBox, int num_tris, ref Vector3d p, ref double sum)
        {
            double[][] corners = fast_winding_corners;
            int t = fast_winding_leaf_start[iBox], end = t + num_tris;
#if NET8_0_OR_GREATER
            // (groups of four triangles in the lanes of a vector: the same terms, bit for bit, FastWindingLeafKernel)
            if (num_tris >= 2 && FastWindingForceScalar == false && FastWindingLeafKernel.Available) {
                for (; t < end; t += 4) {
                    if (FastWindingLeafKernel.TrySum(corners, t, ref p, Math.Min(4, end - t), ref sum) == false)
                        break;      // a triangle that needs the rescaled path: the scalar loop below, from this group on
                }
            }
#endif
            for (; t < end; ++t)
                sum += MathUtil.TriSolidAngle(new Vector3d(corners[0][t], corners[1][t], corners[2][t]), new Vector3d(corners[3][t], corners[4][t], corners[5][t]),
                    new Vector3d(corners[6][t], corners[7][t], corners[8][t]), ref p) / MathUtil.FourPI;
        }

        // The traversal of FastWindingNumber on flat arrays: the DVector lookups of box_to_index, index_list, box_centers and
        // box_extents and the construction of a box per test were about half of the time of a query on a mesh whose queries sum
        // hundreds of exact terms. Per box: its bounds (centre -/+ extents, as AxisAlignedBox3d builds them, the extents
        // padded by box_eps where use_fast_winding_expansion tests the padded box) and the centre and
        // radius of its expansion, so the two tests of a child (contained, expansion allowed) read one entry.
        struct FWFlatBox
        {
            public double MinX, MinY, MinZ, MaxX, MaxY, MaxZ;
            public double CX, CY, CZ, R;
            public bool Cached;
        }
        FWFlatBox[] fast_winding_flat;
        int[] fast_winding_flat_to_index, fast_winding_flat_index_list;
        bool fast_winding_flat_padded;

        void build_fast_winding_flat()
        {
            int n = box_centers.size;
            var flat = new FWFlatBox[n];
            bool padded = fast_winding_pads_boxes();
            for (int i = 0; i < n; ++i) {
                Vector3d c = box_centers[i], e = box_extents[i];
                if (padded)
                    e = new Vector3d(e.x + box_eps, e.y + box_eps, e.z + box_eps);
                ref FWFlatBox f = ref flat[i];
                f.MinX = c.x - e.x; f.MinY = c.y - e.y; f.MinZ = c.z - e.z;
                f.MaxX = c.x + e.x; f.MaxY = c.y + e.y; f.MaxZ = c.z + e.z;
                if (fast_winding_slot[i] >= 0) {
                    ref FWNInfo info = ref FastWindingCache[fast_winding_slot[i]];
                    f.Cached = true;
                    f.CX = info.Center.x; f.CY = info.Center.y; f.CZ = info.Center.z;
                    f.R = info.R;
                }
            }
            var toIndex = new int[box_to_index.size];
            for (int i = 0; i < toIndex.Length; ++i) toIndex[i] = box_to_index[i];
            var list = new int[index_list.size];
            for (int i = 0; i < list.Length; ++i) list[i] = index_list[i];
            fast_winding_flat_to_index = toIndex;
            fast_winding_flat_index_list = list;
            fast_winding_flat_padded = padded;
            fast_winding_flat = flat;
        }

        // the contribution of child box iBox of a box: its expansion if allowed (use_fast_winding_expansion), else its triangles
        double flat_fast_winding_child(int iBox, ref Vector3d p)
        {
            ref FWFlatBox f = ref fast_winding_flat[iBox];
            if (f.Cached
                && (f.MinX <= p.x && f.MinY <= p.y && f.MinZ <= p.z && f.MaxX >= p.x && f.MaxY >= p.y && f.MaxZ >= p.z) == false) {
                // (can_use_fast_winding_cache)
                double dx = p.x - f.CX, dy = p.y - f.CY, dz = p.z - f.CZ;
                double dist_qp = Math.Sqrt(dx * dx + dy * dy + dz * dz);
                double magnitude = Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z)))
                    + Math.Max(Math.Abs(f.CX), Math.Max(Math.Abs(f.CY), Math.Abs(f.CZ)));
                if (dist_qp > FWNBeta * f.R + 3.552713678800501e-15 * magnitude) {
                    double d2 = dist_qp * dist_qp, d5 = d2 * d2 * dist_qp;
                    if (d5 >= 2.2250738585072014e-308 && d5 <= 5.617791046444737e306)
                        return evaluate_box_fast_winding_cache(iBox, ref p);
                }
            }
            return flat_fast_winding_num(iBox, ref p);
        }

        // branch_fast_winding_num on the flat arrays
        double flat_fast_winding_num(int iBox, ref Vector3d p)
        {
            double branch_sum = 0;
            int idx = fast_winding_flat_to_index[iBox];
            int[] list = fast_winding_flat_index_list;
            if (idx < triangles_end) {
                add_leaf_terms(iBox, list[idx], ref p, ref branch_sum);
            } else {
                int iChild1 = list[idx];
                if (iChild1 < 0) {
                    branch_sum += flat_fast_winding_child((-iChild1) - 1, ref p);
                } else {
                    branch_sum += flat_fast_winding_child(iChild1 - 1, ref p);
                    branch_sum += flat_fast_winding_child(list[idx + 1] - 1, ref p);
                }
            }
            return branch_sum;
        }

        struct FWNInfo
        {
            public Vector3d Center;
            public double R;
            public Vector3d Order1Vec;
            public Matrix3d Order2Mat;
        }

        // the expansions, only of the boxes that have one, and the place of a box in them, negative where it has none (arrays: the
        // lookups are in the inner loop of every evaluation)
        FWNInfo[] FastWindingCache;
        int[] fast_winding_slot;
        // the corners of the triangles of the leaves: ax ay az bx by bz cx cy cz per triangle, the leaves in the order in which a traversal meets them (so that the leaves next
        // to each other fill the vectors of the fast sum together), and three triangles more; and the first triangle of a leaf. Stored once: on a mesh of millions of triangles
        // this structure is larger than the mesh (docs/internal/design/FAST_WINDING_DECISIONS.md)
        double[][] fast_winding_corners;
        int[] fast_winding_leaf_start;
        int fast_winding_boxes;     // (how many boxes a traversal can meet)
        /// <summary> Test hook: FastWindingNumber on the reference path (the DVector traversal, the exact terms one triangle at a time with MathUtil.TriSolidAngle) instead of the flat traversal and FastWindingLeafKernel; the same value bit for bit </summary>
        internal bool FastWindingForceScalar;

        /// <summary> Test hook: the number of boxes, and the cache of a box (false if it has none); the cache must have been built by a FastWindingNumber call. </summary>
        internal int BoxCountForTests => box_centers.size;
        internal bool TryGetFastWindingCoefficients(int iBox, out Vector3d center, out double radius, out Vector3d order1, out Matrix3d order2)
        {
            center = Vector3d.Zero; radius = 0; order1 = Vector3d.Zero; order2 = Matrix3d.Zero;
            if (fast_winding_slot == null || fast_winding_slot[iBox] < 0) return false;
            ref FWNInfo info = ref FastWindingCache[fast_winding_slot[iBox]];
            center = info.Center; radius = info.R; order1 = info.Order1Vec; order2 = info.Order2Mat;
            return true;
        }

        protected void build_fast_winding_cache()
        {
            // set this to a larger number to ignore caches if number of triangles is too small.
            // (seems to be no benefit to doing this...is holdover from tree-decomposition FWN code)
            int WINDING_CACHE_THRESH = 1;

            // (scale-free areas: with the absolute epsilon that GetTriInfo had every triangle of a part with edges below about
            // 1e-8 had area 0, so the centre of every box of it was 0/0 and its expansion never used: a part of size 1e-7
            // in a unit frame, eg two spheres next to a part 1e8 away, made every query an exact sum over all their
            // triangles, #693)
            MeshTriInfoCache triCache = new MeshTriInfoCache(mesh, true);

            store_leaf_corners();
            // (a place for every box with two children except the root: build_fast_winding_cache_lists gives an expansion to these. ~place: not computed yet)
            var slots = new int[box_centers.size];
            int expansions = 0;
            for (int iBox = 0; iBox < slots.Length; ++iBox) {
                int idx = box_to_index[iBox];
                slots[iBox] = idx >= triangles_end && index_list[idx] > 0 && iBox != root_index ? ~expansions++ : int.MinValue;
            }
            fast_winding_slot = slots;
            FastWindingCache = new FWNInfo[expansions];
            List<int> root_list;
            build_fast_winding_cache_lists(root_index, 0, WINDING_CACHE_THRESH, out root_list, triCache);
            fast_winding_flat = null;
            build_fast_winding_flat();
        }
        void store_leaf_corners()
        {
            int triangles = 0;
            for (int iBox = 0; iBox < box_to_index.size; ++iBox)
                if (box_to_index[iBox] < triangles_end)
                    triangles += index_list[box_to_index[iBox]];
            var corners = new double[9][];
            for (int k = 0; k < 9; ++k)
                corners[k] = new double[triangles + 3];
            var starts = new int[box_to_index.size];
            triangles = 0;
            fast_winding_boxes = 0;
            store_leaf_corners(root_index, corners, starts, ref triangles);
            fast_winding_corners = corners;
            fast_winding_leaf_start = starts;
        }
        void store_leaf_corners(int iBox, double[][] corners, int[] starts, ref int triangles)
        {
            ++fast_winding_boxes;
            int idx = box_to_index[iBox];
            if (idx >= triangles_end) {
                int child = index_list[idx];
                store_leaf_corners(child < 0 ? -child - 1 : child - 1, corners, starts, ref triangles);
                if (child > 0)
                    store_leaf_corners(index_list[idx + 1] - 1, corners, starts, ref triangles);
                return;
            }
            starts[iBox] = triangles;
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            for (int i = 1; i <= index_list[idx]; ++i, ++triangles) {
                mesh.GetTriVertices(index_list[idx + i], ref a, ref b, ref c);
                FastWindingLeafKernel.StoreTriangle(corners, triangles, a, b, c);
            }
        }

        int build_fast_winding_cache_lists(int iBox, int depth, int tri_count_thresh, out List<int> tri_list, MeshTriInfoCache triCache)
        {
            tri_list = null;

            int idx = box_to_index[iBox];
            if (idx < triangles_end) {            // triange-list case, array is [N t1 t2 ... tN]
                int num_tris = index_list[idx];
                return num_tris;

            } else {                                // internal node, either 1 or 2 child boxes
                int iChild1 = index_list[idx];
                if (iChild1 < 0) {                 // 1 child, descend if nearer than cur min-dist
                    iChild1 = (-iChild1) - 1;
                    int num_child_tris = build_fast_winding_cache_lists(iChild1, depth + 1, tri_count_thresh, out tri_list, triCache);

                    // if count in child is large enough, we already built a cache at lower node
                    return num_child_tris;

                } else {                            // 2 children, descend closest first
                    iChild1 = iChild1 - 1;
                    int iChild2 = index_list[idx + 1] - 1;

                    // let each child build its own cache if it wants. If so, it will return the
                    // list of its child tris
                    List<int> child2_list;
                    int num_tris_1, num_tris_2;
                    if (depth < FastWindingParallelDepth) {
                        var lists = new List<int>[2];
                        var counts = new int[2];
                        gParallel.ForRange(2, (k) => counts[k] = build_fast_winding_cache_lists(k == 0 ? iChild1 : iChild2, depth + 1, tri_count_thresh, out lists[k], triCache));
                        num_tris_1 = counts[0]; num_tris_2 = counts[1];
                        tri_list = lists[0]; child2_list = lists[1];
                    } else {
                        num_tris_1 = build_fast_winding_cache_lists(iChild1, depth + 1, tri_count_thresh, out tri_list, triCache);
                        num_tris_2 = build_fast_winding_cache_lists(iChild2, depth + 1, tri_count_thresh, out child2_list, triCache);
                    }
                    bool build_cache = (num_tris_1 + num_tris_2 > tri_count_thresh);

                    if (depth == 0)
                        return num_tris_1 + num_tris_2;  // cannot build cache at level 0...

                    // collect up the triangles we need. there are various cases depending on what children already did.
                    // The order of the list is the order the coefficient sums run in (and so their last bits): the list of the
                    // second child first if only that one has one (the first child's triangles are appended), otherwise the first
                    // child's, then the second's. Every triangle is below one leaf only, so no duplicates occur.
                    if (tri_list != null || child2_list != null || build_cache) {
                        if (tri_list == null && child2_list != null) {
                            var merged = new List<int>(num_tris_1 + num_tris_2);
                            merged.AddRange(child2_list);
                            collect_triangles(iChild1, merged);
                            tri_list = merged;
                        } else {
                            var merged = new List<int>(num_tris_1 + num_tris_2);
                            if (tri_list == null) collect_triangles(iChild1, merged);
                            else merged.AddRange(tri_list);
                            if (child2_list == null) collect_triangles(iChild2, merged);
                            else merged.AddRange(child2_list);
                            tri_list = merged;
                        }
                    }
                    if (build_cache)
                        make_box_fast_winding_cache(iBox, tri_list, triCache);

                    return (num_tris_1 + num_tris_2);
                }
            }
        }


        // The build with a HashSet per box that the tree used until 2026-11-12; kept (unused: protected, so part of the API of
        // upstream 1.0.324) while build_fast_winding_cache_lists above is the one the cache uses
        protected int build_fast_winding_cache(int iBox, int depth, int tri_count_thresh, out HashSet<int> tri_hash, MeshTriInfoCache triCache)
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
                    int num_child_tris = build_fast_winding_cache(iChild1, depth + 1, tri_count_thresh, out tri_hash, triCache);

                    // if count in child is large enough, we already built a cache at lower node
                    return num_child_tris;

                } else {                            // 2 children, descend closest first
                    iChild1 = iChild1 - 1;
                    int iChild2 = index_list[idx + 1] - 1;

                    // let each child build its own cache if it wants. If so, it will return the
                    // list of its child tris
                    HashSet<int> child2_hash;
                    int num_tris_1, num_tris_2;
                    if (depth < FastWindingParallelDepth) {
                        var hashes = new HashSet<int>[2];
                        var counts = new int[2];
                        gParallel.ForRange(2, (k) => counts[k] = build_fast_winding_cache(k == 0 ? iChild1 : iChild2, depth + 1, tri_count_thresh, out hashes[k], triCache));
                        num_tris_1 = counts[0]; num_tris_2 = counts[1];
                        tri_hash = hashes[0]; child2_hash = hashes[1];
                    } else {
                        num_tris_1 = build_fast_winding_cache(iChild1, depth + 1, tri_count_thresh, out tri_hash, triCache);
                        num_tris_2 = build_fast_winding_cache(iChild2, depth + 1, tri_count_thresh, out child2_hash, triCache);
                    }
                    bool build_cache = (num_tris_1 + num_tris_2 > tri_count_thresh);

                    if (depth == 0)
                        return num_tris_1 + num_tris_2;  // cannot build cache at level 0...

                    // collect up the triangles we need. there are various cases depending on what children already did
                    if (tri_hash != null || child2_hash != null || build_cache) {
                        if (tri_hash == null && child2_hash != null) {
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
                    if (build_cache)
                        make_box_fast_winding_cache(iBox, tri_hash, triCache);

                    return (num_tris_1 + num_tris_2);
                }
            }
        }


        // check if we can use fwn 
        protected bool can_use_fast_winding_cache(int iBox, ref Vector3d q)
        {
            int slot = fast_winding_slot[iBox];
            if (slot < 0)
                return false;
            ref FWNInfo cacheInfo = ref FastWindingCache[slot];

            double dist_qp = cacheInfo.Center.Distance(ref q);
            // (a slack of the coordinates' rounding beside beta R, 2^-48 of their magnitude (exact under 2^k): a point on a
            // triangle is within R of the centre in exact arithmetic, but the stored corners, centre and the query carry
            // rounding of a few units in the last place of the coordinates, which for a part whose size is near that
            // resolution (a sphere of radius 3e-4 at 1e12, collapsed onto a few grid points) let a box above the
            // triangle a point lies on take the expansion; the padded box of before kept those exact)
            Vector3d cc = cacheInfo.Center;
            double magnitude = Math.Max(Math.Abs(q.x), Math.Max(Math.Abs(q.y), Math.Abs(q.z)))
                + Math.Max(Math.Abs(cc.x), Math.Max(Math.Abs(cc.y), Math.Abs(cc.z)));
            if (dist_qp > FWNBeta * cacheInfo.R + 3.552713678800501e-15 * magnitude) {
                // (the expansion divides by the fifth power of the distance (times 4 pi): only where that is a normal double,
                // ie distances from about 2^-204 to 2^203.8. Below, it underflowed to 0 or a subnormal and the value was
                // NaN, infinite or wrong (a sphere of size 2^-210: NaN for every query); above 2^1019, 4 pi d^5 overflows
                // and the second-order term lost its d (x) d part (finite, 18 % off); the exact sum is right there)
                double d2 = dist_qp * dist_qp, d5 = d2 * d2 * dist_qp;
                return d5 >= 2.2250738585072014e-308 && d5 <= 5.617791046444737e306;
            }

            return false;
        }


        // compute FWN cache for all triangles underneath this box
        protected void make_box_fast_winding_cache(int iBox, IEnumerable<int> triangles, MeshTriInfoCache triCache)
        {
            Util.gDevAssert(fast_winding_slot[iBox] < 0);

            // construct cache
            FWNInfo cacheInfo = new FWNInfo();
            FastTriWinding.ComputeCoeffs(Mesh, triangles, ref cacheInfo.Center, ref cacheInfo.R, ref cacheInfo.Order1Vec, ref cacheInfo.Order2Mat, triCache);

            FastWindingCache[~fast_winding_slot[iBox]] = cacheInfo;
            fast_winding_slot[iBox] = ~fast_winding_slot[iBox];
        }

        // evaluate the FWN cache for iBox
        protected double evaluate_box_fast_winding_cache(int iBox, ref Vector3d q)
        {
            ref FWNInfo cacheInfo = ref FastWindingCache[fast_winding_slot[iBox]];

            if (FWNApproxOrder == 2)
                return FastTriWinding.EvaluateOrder2Approx(ref cacheInfo.Center, ref cacheInfo.Order1Vec, ref cacheInfo.Order2Mat, ref q);
            else
                return FastTriWinding.EvaluateOrder1Approx(ref cacheInfo.Center, ref cacheInfo.Order1Vec, ref q);
        }
    }
}
