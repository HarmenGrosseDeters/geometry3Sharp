using System;
using System.Collections;
using System.Collections.Generic;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Linq;
using System.Diagnostics;

// Box tree: nearest triangle and nearest vertex queries
namespace g3
{
    public partial class DMeshAABBTree3
    {
        /// <summary>
        /// Does this ISpatial implementation support nearest-point query? (yes)
        /// </summary>
        public bool SupportsNearestTriangle { get { return true; } }


        /// <summary>
        /// Find the triangle closest to p, strictly closer than fMaxDist, or return DMesh3.InvalidID.
        /// Use MeshQueries.TriangleDistance() to get the closest point and distance.
        /// Throws if the tree is not built or the mesh was modified since Build().
        /// </summary>
        public virtual int FindNearestTriangle(Vector3d p, double fMaxDist = double.MaxValue)
        {
            if (mesh_timestamp != mesh.ShapeTimestamp)
                throw new Exception("DMeshAABBTree3.FindNearestTriangle: mesh has been modified since tree construction");

            double fNearestSqr = squared_limit(fMaxDist);
            if (boxBounds != null) return find_nearest_bounded(p, ref fNearestSqr);
            if (UseFlatNearest) return find_nearest_tri_flat_entry(p, ref fNearestSqr);
            int tNearID = DMesh3.InvalidID;
            find_nearest_tri(root_index, p, ref fNearestSqr, ref tNearID);
            return tNearID;
        }
        /// <summary>
        /// Find the triangle closest to p, strictly closer than fMaxDist, or return DMesh3.InvalidID.
        /// fNearestDistSqr is the SQUARED distance to that triangle (fMaxDist^2, or double.MaxValue, if none was found; 0 for a negative fMaxDist).
        /// Use MeshQueries.TriangleDistance() to get more information
        /// </summary>
        public virtual int FindNearestTriangle(Vector3d p, out double fNearestDistSqr, double fMaxDist = double.MaxValue)
        {
            if (mesh_timestamp != mesh.ShapeTimestamp)
                throw new Exception("DMeshAABBTree3.FindNearestTriangle: mesh has been modified since tree construction");

            fNearestDistSqr = squared_limit(fMaxDist);
            if (boxBounds != null) return find_nearest_bounded(p, ref fNearestDistSqr);
            if (UseFlatNearest) return find_nearest_tri_flat_entry(p, ref fNearestDistSqr);
            int tNearID = DMesh3.InvalidID;
            find_nearest_tri(root_index, p, ref fNearestDistSqr, ref tNearID);
            return tNearID;
        }
        // the square of a distance limit; nothing is closer than a negative limit, as for 0 (its square would be a positive limit)
        internal static double squared_limit(double maxDist)
        {
            if (maxDist < 0)
                return 0;
            return (maxDist < double.MaxValue) ? maxDist * maxDist : double.MaxValue;
        }

        /// <summary>
        /// (internal, convex decomposition, #3130) FindNearestTriangle that stops at the first triangle within stopDistance of p: true
        /// if there is one, then tID is one of them. Else false, and nearestSqr is the squared distance of the nearest triangle below
        /// the value passed in (which stays if there is none). TriangleFilterF is not asked
        /// </summary>
        internal bool FindTriangleWithin(Vector3d p, double stopDistance, ref double nearestSqr, out int tID)
        {
            if (mesh_timestamp != mesh.ShapeTimestamp)
                throw new Exception("DMeshAABBTree3.FindTriangleWithin: mesh has been modified since tree construction");
            tID = DMesh3.InvalidID;
            return mesh.TriangleCount > 0 && find_tri_within(root_index, p, stopDistance, ref nearestSqr, ref tID);
        }
        // the traversal of find_nearest_tri
        bool find_tri_within(int iBox, Vector3d p, double stopDistance, ref double nearestSqr, ref int tID)
        {
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {
                int num_tris = index_list[idx];
                for (int i = 1; i <= num_tris; ++i) {
                    int ti = index_list[idx + i];
                    double dSqr = MeshQueries.TriDistanceSqr(mesh, ti, p);
                    if (dSqr < nearestSqr) {
                        nearestSqr = dSqr;
                        tID = ti;
                        if (Math.Sqrt(Math.Max(0.0, dSqr)) <= stopDistance)
                            return true;
                    }
                }
                return false;
            }
            int iChild1 = index_list[idx];
            if (iChild1 < 0) {
                iChild1 = (-iChild1) - 1;
                return box_distance_sqr(iChild1, p) <= nearestSqr && find_tri_within(iChild1, p, stopDistance, ref nearestSqr, ref tID);
            }
            iChild1 = iChild1 - 1;
            int iChild2 = index_list[idx + 1] - 1;
            double d1 = box_distance_sqr(iChild1, p), d2 = box_distance_sqr(iChild2, p);
            int first = (d1 < d2) ? iChild1 : iChild2, second = (d1 < d2) ? iChild2 : iChild1;
            double df = (d1 < d2) ? d1 : d2, ds = (d1 < d2) ? d2 : d1;
            if (df < nearestSqr) {
                if (find_tri_within(first, p, stopDistance, ref nearestSqr, ref tID))
                    return true;
                if (ds < nearestSqr)
                    return find_tri_within(second, p, stopDistance, ref nearestSqr, ref tID);
            }
            return false;
        }


        /// <summary>
        /// (internal, MeshHausdorffDistance, #873) the triangle nearest to p, comparing the distances as |p - c| to the closest point c
        /// (DistPoint3Triangle3) instead of the squared distances. (Until #3898 those were a form that cancels near the surface to about
        /// 2^-26 E (E the triangle's size) and so may pick a triangle that is farther by that much (eg two coplanar triangles that share
        /// an edge p lies near.) The traversal of FindNearestTriangle (on equal box distances it may visit a box more), deterministic;
        /// InvalidID if the tree has no triangle. distance: |p - c| of the triangle found (double.MaxValue if none, or if none is finite)
        /// </summary>
        internal int FindNearestTriangleByClosestPoint(Vector3d p, out double distance)
        {
            if (mesh_timestamp != mesh.ShapeTimestamp)
                throw new Exception("DMeshAABBTree3.FindNearestTriangleByClosestPoint: mesh has been modified since tree construction");
            distance = double.MaxValue;
            double nearestSqr = double.MaxValue;
            int tNearID = DMesh3.InvalidID;
            find_nearest_tri_closest(root_index, ref p, ref distance, ref nearestSqr, ref tNearID);
            return tNearID;
        }
        void find_nearest_tri_closest(int iBox, ref Vector3d p, ref double nearest, ref double nearestSqr, ref int tID)
        {
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {
                int num_tris = index_list[idx];
                Triangle3d tri = new Triangle3d();
                for (int i = 1; i <= num_tris; ++i) {
                    int ti = index_list[idx + i];
                    if (TriangleFilterF != null && TriangleFilterF(ti) == false)
                        continue;
                    mesh.GetTriVertices(ti, ref tri.V0, ref tri.V1, ref tri.V2);
                    Vector3d closest, bary;
                    DistPoint3Triangle3.DistanceSqr(ref p, ref tri, out closest, out bary);
                    double d = p.Distance(closest);
                    if (d < nearest) {
                        nearest = d; nearestSqr = d * d; tID = ti;
                    } else if (tID == DMesh3.InvalidID)
                        tID = ti;       // (a distance that is not finite: a triangle all the same, replaced by any finite one)
                }
            } else {
                // (boxes in the order and with the tests of find_nearest_tri, against the square of the nearest distance so far)
                int iChild1 = index_list[idx];
                if (iChild1 < 0) {
                    iChild1 = (-iChild1) - 1;
                    if (box_distance_sqr(iChild1, p) <= nearestSqr)
                        find_nearest_tri_closest(iChild1, ref p, ref nearest, ref nearestSqr, ref tID);
                } else {
                    iChild1 = iChild1 - 1;
                    int iChild2 = index_list[idx + 1] - 1;
                    double d1 = box_distance_sqr(iChild1, p), d2 = box_distance_sqr(iChild2, p);
                    int first = (d1 < d2) ? iChild1 : iChild2, second = (d1 < d2) ? iChild2 : iChild1;
                    double df = Math.Min(d1, d2), ds = (d1 < d2) ? d2 : d1;
                    if (df <= nearestSqr) {
                        find_nearest_tri_closest(first, ref p, ref nearest, ref nearestSqr, ref tID);
                        if (ds <= nearestSqr)
                            find_nearest_tri_closest(second, ref p, ref nearest, ref nearestSqr, ref tID);
                    }
                }
            }
        }

        protected void find_nearest_tri(int iBox, Vector3d p, ref double fNearestSqr, ref int tID)
        {
#if NET5_0_OR_GREATER
            int idx = Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(box_to_index.RawBuffer), (nint)iBox);
            ref int il = ref MemoryMarshal.GetArrayDataReference(index_list.RawBuffer);
            if ( idx < triangles_end ) {            // triange-list case, array is [N t1 t2 ... tN]
                int num_tris = Unsafe.Add(ref il, (nint)idx);
                for (int i = 1; i <= num_tris; ++i) {
                    int ti = Unsafe.Add(ref il, (nint)(idx + i));
#else
            int idx = box_to_index[iBox];
            if ( idx < triangles_end ) {            // triange-list case, array is [N t1 t2 ... tN]
                int num_tris = index_list[idx];
                for (int i = 1; i <= num_tris; ++i) {
                    int ti = index_list[idx + i];
#endif
                    if (TriangleFilterF != null && TriangleFilterF(ti) == false)
                        continue;
                    double fTriDistSqr = MeshQueries.TriDistanceSqr(mesh, ti, p);
                    if ( fTriDistSqr < fNearestSqr ) {
                        fNearestSqr = fTriDistSqr;
                        tID = ti;
                    }
                }

            } else {                                // internal node, either 1 or 2 child boxes
#if NET5_0_OR_GREATER
                int iChild1 = Unsafe.Add(ref il, (nint)idx);
#else
                int iChild1 = index_list[idx];
#endif
                if ( iChild1 < 0 ) {                 // 1 child, descend if nearer than cur min-dist
                    iChild1 = (-iChild1) - 1;
                    double fChild1DistSqr = box_distance_sqr(iChild1, p);
                    if ( fChild1DistSqr <= fNearestSqr )
                        find_nearest_tri(iChild1, p, ref fNearestSqr, ref tID);

                } else {                            // 2 children, descend closest first
                    iChild1 = iChild1 - 1;
#if NET5_0_OR_GREATER
                    int iChild2 = Unsafe.Add(ref il, (nint)(idx + 1)) - 1;
#else
                    int iChild2 = index_list[idx + 1] - 1;
#endif

                    double fChild1DistSqr = box_distance_sqr(iChild1, p);
                    double fChild2DistSqr = box_distance_sqr(iChild2, p);
                    if (fChild1DistSqr < fChild2DistSqr) {
                        if (fChild1DistSqr < fNearestSqr) {
                            find_nearest_tri(iChild1, p, ref fNearestSqr, ref tID);
                            if (fChild2DistSqr < fNearestSqr)
                                find_nearest_tri(iChild2, p, ref fNearestSqr, ref tID);
                        }
                    } else {
                        if (fChild2DistSqr < fNearestSqr) {
                            find_nearest_tri(iChild2, p, ref fNearestSqr, ref tID);
                            if (fChild1DistSqr < fNearestSqr)
                                find_nearest_tri(iChild1, p, ref fNearestSqr, ref tID);
                        }
                    }

                }
            }
        }



        /// <summary>
        /// (internal, the band certificate of MeshOffset, #3201) which of several triangles FindNearestTriangle visits first. A caller that has all
        /// triangles near a point at hand can so name the triangle that FindNearestTriangle returns, without the search.
        /// Made for the tree as it is; queries are thread safe
        /// </summary>
        internal sealed class NearestOrder
        {
            readonly DMeshAABBTree3 tree;
            readonly int[] parent, depth;           // per box
            readonly int[] leaf, position;          // per triangle: its box, its place in the box's list

            /// <summary> false: the tree has a box with two parents (some bottom-up trees), or it is not up to date. Do not ask then </summary>
            public readonly bool Valid;

            public NearestOrder(DMeshAABBTree3 tree)
            {
                this.tree = tree;
                if (tree.mesh_timestamp != tree.mesh.ShapeTimestamp || tree.mesh.TriangleCount == 0) return;
                int n = tree.box_centers.Length;
                parent = new int[n];
                depth = new int[n];
                leaf = new int[tree.mesh.MaxTriangleID];
                position = new int[leaf.Length];
                for (int i = 0; i < n; ++i) depth[i] = -1;
                for (int i = 0; i < leaf.Length; ++i) leaf[i] = -1;
                var stack = new Stack<int>();
                stack.Push(tree.root_index);
                parent[tree.root_index] = -1;
                depth[tree.root_index] = 0;
                while (stack.Count > 0) {
                    int box = stack.Pop(), idx = tree.box_to_index[box];
                    if (idx < tree.triangles_end) {
                        for (int i = 1; i <= tree.index_list[idx]; ++i) {
                            int t = tree.index_list[idx + i];
                            if (leaf[t] >= 0) return;
                            leaf[t] = box;
                            position[t] = i;
                        }
                        continue;
                    }
                    int i0 = tree.index_list[idx];
                    int children = (i0 < 0) ? 1 : 2;
                    for (int k = 0; k < children; ++k) {
                        int child = (i0 < 0) ? -i0 - 1 : tree.index_list[idx + k] - 1;
                        if (depth[child] >= 0) return;
                        depth[child] = depth[box] + 1;
                        parent[child] = box;
                        stack.Push(child);
                    }
                }
                Valid = true;
            }

            /// <summary> the squared distance from p to the box of triangle t, as the search computes it; the boxes above it are at most as far, up to
            /// a few units in the last place of the coordinates. The search visits t if all of them are nearer than the nearest triangle </summary>
            public double BoxDistanceSqr(int t, Vector3d p) { return tree.box_distance_sqr(leaf[t], p); }

            /// <summary> true if the search for p comes to triangle a before triangle b (it visits both) </summary>
            public bool Before(int a, int b, Vector3d p)
            {
                int x = leaf[a], y = leaf[b];
                if (x == y) return position[a] < position[b];
                int fx = x, fy = y;         // the children of the common box through which the two are reached
                while (depth[x] > depth[y]) { fx = x; x = parent[x]; }
                while (depth[y] > depth[x]) { fy = y; y = parent[y]; }
                while (x != y) { fx = x; fy = y; x = parent[x]; y = parent[y]; }
                double dx = tree.box_distance_sqr(fx, p), dy = tree.box_distance_sqr(fy, p);
                if (dx != dy) return dx < dy;
                return fx != tree.index_list[tree.box_to_index[x]] - 1;     // (equally far: find_nearest_tri takes the second child)
            }
        }

        /// <summary>
        /// Find the vertex closest to p, strictly closer than fMaxDist, or return DMesh3.InvalidID.
        /// Only vertices of triangles in the tree are considered (isolated vertices are never found).
        /// </summary>
        public virtual int FindNearestVertex(Vector3d p, double fMaxDist = double.MaxValue)
        {
            if (mesh_timestamp != mesh.ShapeTimestamp)
                throw new Exception("DMeshAABBTree3.FindNearestVertex: mesh has been modified since tree construction");

            double fNearestSqr = squared_limit(fMaxDist);
            int vNearID = DMesh3.InvalidID;
            find_nearest_vtx(root_index, p, ref fNearestSqr, ref vNearID);
            return vNearID;
        }
        protected void find_nearest_vtx(int iBox, Vector3d p, ref double fNearestSqr, ref int vid)
        {
#if NET5_0_OR_GREATER
            int idx = Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(box_to_index.RawBuffer), (nint)iBox);
            ref int il = ref MemoryMarshal.GetArrayDataReference(index_list.RawBuffer);
            if (idx < triangles_end) {            // triange-list case, array is [N t1 t2 ... tN]
                int num_tris = Unsafe.Add(ref il, (nint)idx);
                for (int i = 1; i <= num_tris; ++i) {
                    int ti = Unsafe.Add(ref il, (nint)(idx + i));
#else
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {            // triange-list case, array is [N t1 t2 ... tN]
                int num_tris = index_list[idx];
                for (int i = 1; i <= num_tris; ++i) {
                    int ti = index_list[idx + i];
#endif
                    if (TriangleFilterF != null && TriangleFilterF(ti) == false)
                        continue;
                    Vector3i tv = mesh.GetTriangle(ti);
                    for ( int j = 0; j < 3; ++j ) {
                        double dsqr = mesh.GetVertex(tv[j]).DistanceSquared(ref p);
                        if (  dsqr < fNearestSqr ) {
                            fNearestSqr = dsqr;
                            vid = tv[j];
                        }
                    }
                }

            } else {                                // internal node, either 1 or 2 child boxes
#if NET5_0_OR_GREATER
                int iChild1 = Unsafe.Add(ref il, (nint)idx);
#else
                int iChild1 = index_list[idx];
#endif
                if (iChild1 < 0) {                 // 1 child, descend if nearer than cur min-dist
                    iChild1 = (-iChild1) - 1;
                    double fChild1DistSqr = box_distance_sqr(iChild1, p);
                    if (fChild1DistSqr <= fNearestSqr)
                        find_nearest_vtx(iChild1, p, ref fNearestSqr, ref vid);

                } else {                            // 2 children, descend closest first
                    iChild1 = iChild1 - 1;
#if NET5_0_OR_GREATER
                    int iChild2 = Unsafe.Add(ref il, (nint)(idx + 1)) - 1;
#else
                    int iChild2 = index_list[idx + 1] - 1;
#endif

                    double fChild1DistSqr = box_distance_sqr(iChild1, p);
                    double fChild2DistSqr = box_distance_sqr(iChild2, p);
                    if (fChild1DistSqr < fChild2DistSqr) {
                        if (fChild1DistSqr < fNearestSqr) {
                            find_nearest_vtx(iChild1, p, ref fNearestSqr, ref vid);
                            if (fChild2DistSqr < fNearestSqr)
                                find_nearest_vtx(iChild2, p, ref fNearestSqr, ref vid);
                        }
                    } else {
                        if (fChild2DistSqr < fNearestSqr) {
                            find_nearest_vtx(iChild2, p, ref fNearestSqr, ref vid);
                            if (fChild1DistSqr < fNearestSqr)
                                find_nearest_vtx(iChild1, p, ref fNearestSqr, ref vid);
                        }
                    }

                }
            }
        }
    }
}
