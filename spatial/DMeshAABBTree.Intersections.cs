using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using System.Diagnostics;

// Box tree: intersection tests with triangles, meshes and other trees, and the nearest pair of two trees
namespace g3
{
    public partial class DMeshAABBTree3
    {
        /// <summary>
        /// Return true if *any* triangle of testMesh intersects with our tree.
        /// Use TransformF to transform vertices of testMesh into space of this tree.
        /// If bBoundsCheck is false, we skip bbox/bbox early-out.
        /// This tests each triangle of testMesh against the tree; for two large meshes,
        /// TestIntersection(DMeshAABBTree3) is faster.
        /// </summary>
        public virtual bool TestIntersection(IMesh testMesh, Func<Vector3d, Vector3d> TransformF = null, bool bBoundsCheck = true)
        {
            if (mesh_timestamp != mesh.ShapeTimestamp)
                throw new Exception("DMeshAABBTree3.TestIntersection: mesh has been modified since tree construction");

            if (bBoundsCheck) {
                AxisAlignedBox3d meshBox = MeshMeasurements.Bounds(testMesh, TransformF);
                if (box_box_intersect(root_index, ref meshBox) == false )
                    return false;
            }

            if (TransformF == null)
                TransformF = (x) => { return x; };

            Triangle3d test_tri = new Triangle3d();
            foreach (int tid in testMesh.TriangleIndices()) {
                Index3i tri = testMesh.GetTriangle(tid);
                test_tri.V0 = TransformF(testMesh.GetVertex(tri.a));
                test_tri.V1 = TransformF(testMesh.GetVertex(tri.b));
                test_tri.V2 = TransformF(testMesh.GetVertex(tri.c));
                if (TestIntersection(test_tri))
                    return true;
            }
            return false;
        }

        /// <summary>
        /// Returns true if triangle intersects any triangle of our mesh
        /// </summary>
        public virtual bool TestIntersection(Triangle3d triangle)
        {
            if (mesh_timestamp != mesh.ShapeTimestamp)
                throw new Exception("DMeshAABBTree3.TestIntersection: mesh has been modified since tree construction");

            AxisAlignedBox3d triBounds = BoundsUtil.Bounds(ref triangle);
            int interTri = find_any_intersection(root_index, ref triangle, ref triBounds);
            return (interTri >= 0);
        }


        protected int find_any_intersection(int iBox, ref Triangle3d triangle, ref AxisAlignedBox3d triBounds)
        {
            int idx = box_to_index[iBox];
            if ( idx < triangles_end ) {            // triange-list case, array is [N t1 t2 ... tN]
                Triangle3d box_tri = new Triangle3d();
                int num_tris = index_list[idx];
                for (int i = 1; i <= num_tris; ++i) {
                    int ti = index_list[idx + i];
                    if (TriangleFilterF != null && TriangleFilterF(ti) == false)
                        continue;
                    mesh.GetTriVertices(ti, ref box_tri.V0, ref box_tri.V1, ref box_tri.V2);
                    if ( IntrTriangle3Triangle3.Intersects(ref triangle, ref box_tri))
                        return ti;
                }
            } else {                                // internal node, either 1 or 2 child boxes
                int iChild1 = index_list[idx];
                if ( iChild1 < 0 ) {                 // 1 child, descend if nearer than cur min-dist
                    iChild1 = (-iChild1) - 1;
                    if ( box_box_intersect(iChild1, ref triBounds) )
                        return find_any_intersection(iChild1, ref triangle, ref triBounds);

                } else {                            // 2 children, descend closest first
                    iChild1 = iChild1 - 1;
                    int iChild2 = index_list[idx + 1] - 1;

                    int interTri = -1;
                    if ( box_box_intersect(iChild1, ref triBounds) ) 
                        interTri = find_any_intersection(iChild1, ref triangle, ref triBounds);
                    if ( interTri == -1 && box_box_intersect(iChild2, ref triBounds) )
                        interTri = find_any_intersection(iChild2, ref triangle, ref triBounds);
                    return interTri;
                }
            }

            return -1;
        }






        /// <summary>
        /// Returns true if there is *any* intersection between our mesh and 'other' mesh.
        /// TransformF takes vertices of otherTree into our tree - can be null if in same coord space. It must be an affine map
        /// (rotation, scale, shear, translation): the boxes of otherTree are transformed by their corners.
        /// Both trees must be built and current with their meshes. Returns false if one mesh is entirely inside the other
        /// without the surfaces crossing.
        /// </summary>
        public virtual bool TestIntersection(DMeshAABBTree3 otherTree, Func<Vector3d, Vector3d> TransformF = null)
        {
            if (mesh_timestamp != mesh.ShapeTimestamp)
                throw new Exception("DMeshAABBTree3.TestIntersection: mesh has been modified since tree construction");

            check_other_tree(otherTree, "TestIntersection");

            if (UseFlatNearest)
                return test_intersection_flat_entry(otherTree, TransformF);

            if (find_any_intersection(root_index, otherTree, TransformF, otherTree.root_index, 0))
                return true;

            return false;
        }

        // A never-built tree must be told apart first: on a new empty mesh its timestamp still matches.
        void check_other_tree(DMeshAABBTree3 otherTree, string sQuery)
        {
            if (otherTree.box_to_index == null)
                throw new Exception("DMeshAABBTree3." + sQuery + ": other tree has not been built");
            if (otherTree.mesh_timestamp != otherTree.mesh.ShapeTimestamp)
                throw new Exception("DMeshAABBTree3." + sQuery + ": other mesh has been modified since tree construction");
        }

        protected bool find_any_intersection(int iBox, DMeshAABBTree3 otherTree, Func<Vector3d, Vector3d> TransformF, int oBox, int depth)
        {
            int idx = box_to_index[iBox];
            int odx = otherTree.box_to_index[oBox];

            if (idx < triangles_end && odx < otherTree.triangles_end) {
                // ok we are at triangles for both trees, do triangle-level testing
                Triangle3d tri = new Triangle3d(), otri = new Triangle3d();
                int num_tris = index_list[idx], onum_tris = otherTree.index_list[odx];

                // can re-use because Test() doesn't cache anything
                //IntrTriangle3Triangle3 intr = new IntrTriangle3Triangle3(new Triangle3d(), new Triangle3d());

                // outer iteration is "other" tris that need to be transformed (more expensive)
                for (int j = 1; j <= onum_tris; ++j) {
                    int tj = otherTree.index_list[odx + j];
                    if (otherTree.TriangleFilterF != null && otherTree.TriangleFilterF(tj) == false)
                        continue;
                    otherTree.mesh.GetTriVertices(tj, ref otri.V0, ref otri.V1, ref otri.V2);
                    if (TransformF != null) {
                        otri.V0 = TransformF(otri.V0);
                        otri.V1 = TransformF(otri.V1);
                        otri.V2 = TransformF(otri.V2);
                    }

                    // inner iteration over "our" triangles
                    for (int i = 1; i <= num_tris; ++i) {
                        int ti = index_list[idx + i];
                        if (TriangleFilterF != null && TriangleFilterF(ti) == false)
                            continue;
                        mesh.GetTriVertices(ti, ref tri.V0, ref tri.V1, ref tri.V2);
                        if (IntrTriangle3Triangle3.Intersects(ref otri, ref tri))
                            return true;
                    }
                }
                return false;
            }

            // we either descend "our" tree or the other tree
            //   - if we have hit triangles on "our" tree, we have to descend other
            //   - if we hit triangles on "other", we have to descend ours
            //   - otherwise, we alternate at each depth. This produces wider
            //     branching but is significantly faster (~10x) for both hits and misses
            bool bDescendOther = (idx < triangles_end || depth % 2 == 0);
            if (bDescendOther && odx < otherTree.triangles_end)
                bDescendOther = false;      // can't
            
            if (bDescendOther) {
                // ok we hit triangles on our side but we need to still reach triangles on
                // the other side, so we descend "their" children

                // [TODO] could we do efficient box.intersects(transform(box)) test?
                //   ( Contains() on each xformed point? )
                AxisAlignedBox3d bounds = get_boxd(iBox);

                int oChild1 = otherTree.index_list[odx];
                if ( oChild1 < 0 ) {                 // 1 child, descend if nearer than cur min-dist
                    oChild1 = (-oChild1) - 1;
                    AxisAlignedBox3d oChild1Box = otherTree.get_boxd(oChild1, TransformF);
                    if (oChild1Box.Intersects(bounds) )
                        return find_any_intersection(iBox, otherTree, TransformF, oChild1, depth + 1);

                } else {                            // 2 children
                    oChild1 = oChild1 - 1;          // [TODO] could descend one w/ larger overlap volume first??
                    int oChild2 = otherTree.index_list[odx + 1] - 1;

                    bool intersects = false;
                    AxisAlignedBox3d oChild1Box = otherTree.get_boxd(oChild1, TransformF);
                    if ( oChild1Box.Intersects(bounds) ) 
                        intersects = find_any_intersection(iBox, otherTree, TransformF, oChild1, depth + 1);

                    if (intersects == false) {
                        AxisAlignedBox3d oChild2Box = otherTree.get_boxd(oChild2, TransformF);
                        if ( oChild2Box.Intersects(bounds) )
                            intersects = find_any_intersection(iBox, otherTree, TransformF, oChild2, depth + 1);
                    }
                    return intersects;
                }


            } else {
                // descend our tree nodes if they intersect w/ current bounds of other tree
                AxisAlignedBox3d oBounds = otherTree.get_boxd(oBox, TransformF);

                int iChild1 = index_list[idx];
                if ( iChild1 < 0 ) {                 // 1 child, descend if nearer than cur min-dist
                    iChild1 = (-iChild1) - 1;
                    if ( box_box_intersect(iChild1, ref oBounds) )
                        return find_any_intersection(iChild1, otherTree, TransformF, oBox, depth + 1);

                } else {                            // 2 children
                    iChild1 = iChild1 - 1;          // [TODO] could descend one w/ larger overlap volume first??
                    int iChild2 = index_list[idx + 1] - 1;

                    bool intersects = false;
                    if ( box_box_intersect(iChild1, ref oBounds) ) 
                        intersects = find_any_intersection(iChild1, otherTree, TransformF, oBox, depth + 1);
                    if ( intersects == false && box_box_intersect(iChild2, ref oBounds) )
                        intersects = find_any_intersection(iChild2, otherTree, TransformF, oBox, depth + 1);
                    return intersects;
                }

            }
            return false;
        }





        /// <summary>
        /// Single-point intersection found by FindAllIntersections: t0 is the triangle of this tree's mesh,
        /// t1 the triangle of the other mesh.
        /// </summary>
        public struct PointIntersection
        {
            public int t0, t1;
            public Vector3d point;
        }
        /// <summary>
        /// Segment intersection [point0, point1] found by FindAllIntersections: t0 is the triangle of this tree's mesh,
        /// t1 the triangle of the other mesh.
        /// </summary>
        public struct SegmentIntersection
        {
            public int t0, t1;
            public Vector3d point0, point1;
        }
        /// <summary>
        /// Result of FindAllIntersections: lists of point and segment intersections (never null, possibly empty)
        /// </summary>
        public class IntersectionsQueryResult
        {
            public List<PointIntersection> Points;
            public List<SegmentIntersection> Segments;
        }


        /// <summary>
        /// Compute all intersections between two Meshes. 
        /// TransformF argument transforms vertices of otherTree to our tree (can be null if in same coord space). It must be an
        /// affine map: the boxes of otherTree are transformed by their corners.
        /// Returns pairs of intersecting triangles, which could intersect in either point or segment,
        /// in result.Points and result.Segments (points are in the coordinates of this tree).
        /// Currently *does not* return coplanar intersections. Both trees must be built and current with their meshes.
        /// A contact with a degenerate triangle (collinear or coincident corners) has no points and is not returned either,
        /// although TestIntersection() returns true for it.
        /// </summary>
        public virtual IntersectionsQueryResult FindAllIntersections(DMeshAABBTree3 otherTree, Func<Vector3d, Vector3d> TransformF = null)
        {
            if (mesh_timestamp != mesh.ShapeTimestamp)
                throw new Exception("DMeshAABBTree3.FindIntersections: mesh has been modified since tree construction");

            check_other_tree(otherTree, "FindAllIntersections");

            IntersectionsQueryResult result = new IntersectionsQueryResult();
            result.Points = new List<PointIntersection>();
            result.Segments = new List<SegmentIntersection>();

            IntrTriangle3Triangle3 intr = new IntrTriangle3Triangle3(new Triangle3d(), new Triangle3d());
            if (UseFlatNearest)
                find_intersections_flat_entry(otherTree, TransformF, intr, result);
            else
                find_intersections(root_index, otherTree, TransformF, otherTree.root_index, 0, intr, result);

            return result;
        }

        protected void find_intersections(int iBox, DMeshAABBTree3 otherTree, Func<Vector3d, Vector3d> TransformF, 
                                          int oBox, int depth,
                                          IntrTriangle3Triangle3 intr, IntersectionsQueryResult result)
        {
            int idx = box_to_index[iBox];
            int odx = otherTree.box_to_index[oBox];

            if (idx < triangles_end && odx < otherTree.triangles_end) {
                // ok we are at triangles for both trees, do triangle-level testing
                Triangle3d tri = new Triangle3d(), otri = new Triangle3d();
                int num_tris = index_list[idx], onum_tris = otherTree.index_list[odx];

                // outer iteration is "other" tris that need to be transformed (more expensive)
                for (int j = 1; j <= onum_tris; ++j) {
                    int tj = otherTree.index_list[odx + j];
                    if (otherTree.TriangleFilterF != null && otherTree.TriangleFilterF(tj) == false)
                        continue;
                    otherTree.mesh.GetTriVertices(tj, ref otri.V0, ref otri.V1, ref otri.V2);
                    if (TransformF != null) {
                        otri.V0 = TransformF(otri.V0);
                        otri.V1 = TransformF(otri.V1);
                        otri.V2 = TransformF(otri.V2);
                    }
                    intr.Triangle0 = otri;

                    // inner iteration over "our" triangles
                    for (int i = 1; i <= num_tris; ++i) {
                        int ti = index_list[idx + i];
                        if (TriangleFilterF != null && TriangleFilterF(ti) == false)
                            continue;
                        mesh.GetTriVertices(ti, ref tri.V0, ref tri.V1, ref tri.V2);
                        intr.Triangle1 = tri;

                        // [RMS] Test() is much faster than Find() so it makes sense to call it first, as most
                        // triangles will not intersect (right?)
                        // (Quantity 0: a contact with a degenerate triangle, for which Find() has no points)
                        if (intr.Test()) {
                            if ( intr.Find() && intr.Quantity > 0 ) { 
                                if (intr.Quantity == 1) {
                                    result.Points.Add(new PointIntersection() 
                                            { t0 = ti, t1 = tj, point = intr.Points[0] });
                                } else if (intr.Quantity == 2) {
                                    result.Segments.Add( new SegmentIntersection() 
                                            { t0 = ti, t1 = tj, point0 = intr.Points[0], point1 = intr.Points[1] });
                                } else {
                                    throw new Exception("DMeshAABBTree.find_intersections: found quantity " + intr.Quantity );
                                }
                                }
                        }
                    }
                }

                // done these nodes
                return;
            }

            // we either descend "our" tree or the other tree
            //   - if we have hit triangles on "our" tree, we have to descend other
            //   - if we hit triangles on "other", we have to descend ours
            //   - otherwise, we alternate at each depth. This produces wider
            //     branching but is significantly faster (~10x) for both hits and misses
            bool bDescendOther = (idx < triangles_end || depth % 2 == 0);
            if (bDescendOther && odx < otherTree.triangles_end)
                bDescendOther = false;      // can't
            
            if (bDescendOther) {
                // ok we hit triangles on our side but we need to still reach triangles on
                // the other side, so we descend "their" children

                // [TODO] could we do efficient box.intersects(transform(box)) test?
                //   ( Contains() on each xformed point? )
                AxisAlignedBox3d bounds = get_boxd(iBox);

                int oChild1 = otherTree.index_list[odx];
                if ( oChild1 < 0 ) {                 // 1 child, descend if nearer than cur min-dist
                    oChild1 = (-oChild1) - 1;
                    AxisAlignedBox3d oChild1Box = otherTree.get_boxd(oChild1, TransformF);
                    if (oChild1Box.Intersects(bounds) )
                        find_intersections(iBox, otherTree, TransformF, oChild1, depth + 1, intr, result);

                } else {                            // 2 children
                    oChild1 = oChild1 - 1;

                    AxisAlignedBox3d oChild1Box = otherTree.get_boxd(oChild1, TransformF);
                    if ( oChild1Box.Intersects(bounds) ) 
                        find_intersections(iBox, otherTree, TransformF, oChild1, depth + 1, intr, result);

                    int oChild2 = otherTree.index_list[odx + 1] - 1;
                    AxisAlignedBox3d oChild2Box = otherTree.get_boxd(oChild2, TransformF);
                    if ( oChild2Box.Intersects(bounds) )
                        find_intersections(iBox, otherTree, TransformF, oChild2, depth + 1, intr, result);
                }

            } else {
                // descend our tree nodes if they intersect w/ current bounds of other tree
                AxisAlignedBox3d oBounds = otherTree.get_boxd(oBox, TransformF);

                int iChild1 = index_list[idx];
                if ( iChild1 < 0 ) {                 // 1 child, descend if nearer than cur min-dist
                    iChild1 = (-iChild1) - 1;
                    if ( box_box_intersect(iChild1, ref oBounds) )
                        find_intersections(iChild1, otherTree, TransformF, oBox, depth + 1, intr, result);

                } else {                            // 2 children
                    iChild1 = iChild1 - 1;          
                    if ( box_box_intersect(iChild1, ref oBounds) ) 
                        find_intersections(iChild1, otherTree, TransformF, oBox, depth + 1, intr, result);

                    int iChild2 = index_list[idx + 1] - 1;
                    if ( box_box_intersect(iChild2, ref oBounds) )
                        find_intersections(iChild2, otherTree, TransformF, oBox, depth + 1, intr, result);
                }

            }
        }






        /// <summary>
        /// Find nearest pair of triangles on this tree with otherTree, strictly closer than max_dist.
        /// Both trees must be built and current with their meshes.
        /// TransformF transforms vertices of otherTree into our coordinates. can be null. It must be an affine map: the boxes
        /// of otherTree are transformed by their corners.
        /// Returns triangle-id pair (my_tri,other_tri), or Index2i.Max if there is none.
        /// distance is the (unsquared) distance between the pair. If there is none: max_dist (0 if it is negative), up to the rounding of its square, and double.MaxValue if that square overflows.
        /// Use MeshQueries.TrianglesDistance() to get more information
        /// </summary>
        public virtual Index2i FindNearestTriangles(DMeshAABBTree3 otherTree, Func<Vector3d, Vector3d> TransformF, out double distance, double max_dist = double.MaxValue)
        {
            if (mesh_timestamp != mesh.ShapeTimestamp)
                throw new Exception("DMeshAABBTree3.TestIntersection: mesh has been modified since tree construction");

            check_other_tree(otherTree, "FindNearestTriangles");

            double nearest_sqr = squared_limit(max_dist);
            Index2i nearest_pair = Index2i.Max;

            find_nearest_triangles(root_index, otherTree, TransformF, otherTree.root_index, 0, ref nearest_sqr, ref nearest_pair);
            distance = (nearest_sqr < double.MaxValue) ? Math.Sqrt(nearest_sqr) : double.MaxValue;
            return nearest_pair;
        }

        protected void find_nearest_triangles(int iBox, DMeshAABBTree3 otherTree, Func<Vector3d, Vector3d> TransformF, int oBox, int depth, ref double nearest_sqr, ref Index2i nearest_pair)
        {
            int idx = box_to_index[iBox];
            int odx = otherTree.box_to_index[oBox];

            if (idx < triangles_end && odx < otherTree.triangles_end) {
                // ok we are at triangles for both trees, do triangle-level testing
                Triangle3d tri = new Triangle3d(), otri = new Triangle3d();
                int num_tris = index_list[idx], onum_tris = otherTree.index_list[odx];

                DistTriangle3Triangle3 dist = new DistTriangle3Triangle3(new Triangle3d(), new Triangle3d());

                // outer iteration is "other" tris that need to be transformed (more expensive)
                for (int j = 1; j <= onum_tris; ++j) {
                    int tj = otherTree.index_list[odx + j];
                    if (otherTree.TriangleFilterF != null && otherTree.TriangleFilterF(tj) == false)
                        continue;
                    otherTree.mesh.GetTriVertices(tj, ref otri.V0, ref otri.V1, ref otri.V2);
                    if (TransformF != null) {
                        otri.V0 = TransformF(otri.V0);
                        otri.V1 = TransformF(otri.V1);
                        otri.V2 = TransformF(otri.V2);
                    }
                    dist.Triangle0 = otri;

                    // inner iteration over "our" triangles
                    for (int i = 1; i <= num_tris; ++i) {
                        int ti = index_list[idx + i];
                        if (TriangleFilterF != null && TriangleFilterF(ti) == false)
                            continue;
                        mesh.GetTriVertices(ti, ref tri.V0, ref tri.V1, ref tri.V2);
                        dist.Triangle1 = tri;
                        double dist_sqr = dist.GetSquared();
                        if ( dist_sqr < nearest_sqr ) {
                            nearest_sqr = dist_sqr;
                            nearest_pair = new Index2i(ti, tj);
                        }
                    }
                }

                return;
            }

            // we either descend "our" tree or the other tree
            //   - if we have hit triangles on "our" tree, we have to descend other
            //   - if we hit triangles on "other", we have to descend ours
            //   - otherwise, we alternate at each depth. This produces wider
            //     branching but is significantly faster (~10x) for both hits and misses
            bool bDescendOther = (idx < triangles_end || depth % 2 == 0);
            if (bDescendOther && odx < otherTree.triangles_end)
                bDescendOther = false;      // can't

            if (bDescendOther) {
                // ok we reached triangles on our side but we need to still reach triangles on
                // the other side, so we descend "their" children
                AxisAlignedBox3d bounds = get_boxd(iBox);

                int oChild1 = otherTree.index_list[odx];
                if (oChild1 < 0) {                 // 1 child, descend if nearer than cur min-dist
                    oChild1 = (-oChild1) - 1;
                    AxisAlignedBox3d oChild1Box = otherTree.get_boxd(oChild1, TransformF);
                    if (oChild1Box.DistanceSquared(ref bounds) < nearest_sqr)
                        find_nearest_triangles(iBox, otherTree, TransformF, oChild1, depth + 1, ref nearest_sqr, ref nearest_pair);

                } else {                            // 2 children
                    oChild1 = oChild1 - 1;          
                    int oChild2 = otherTree.index_list[odx + 1] - 1;

                    AxisAlignedBox3d oChild1Box = otherTree.get_boxd(oChild1, TransformF);
                    AxisAlignedBox3d oChild2Box = otherTree.get_boxd(oChild2, TransformF);

                    // descend closer box first
                    double d1Sqr = oChild1Box.DistanceSquared(ref bounds);
                    double d2Sqr = oChild2Box.DistanceSquared(ref bounds);
                    if (d2Sqr < d1Sqr) {
                        if (d2Sqr < nearest_sqr)
                            find_nearest_triangles(iBox, otherTree, TransformF, oChild2, depth + 1, ref nearest_sqr, ref nearest_pair);
                        if (d1Sqr < nearest_sqr)
                            find_nearest_triangles(iBox, otherTree, TransformF, oChild1, depth + 1, ref nearest_sqr, ref nearest_pair);
                    } else {
                        if (d1Sqr < nearest_sqr)
                            find_nearest_triangles(iBox, otherTree, TransformF, oChild1, depth + 1, ref nearest_sqr, ref nearest_pair);
                        if (d2Sqr < nearest_sqr)
                            find_nearest_triangles(iBox, otherTree, TransformF, oChild2, depth + 1, ref nearest_sqr, ref nearest_pair);
                    }

                }

            } else {
                // descend our tree nodes if they intersect w/ current bounds of other tree
                AxisAlignedBox3d oBounds = otherTree.get_boxd(oBox, TransformF);

                int iChild1 = index_list[idx];
                if (iChild1 < 0) {                 // 1 child, descend if nearer than cur min-dist
                    iChild1 = (-iChild1) - 1;
                    if (box_box_distsqr(iChild1, ref oBounds) < nearest_sqr)
                        find_nearest_triangles(iChild1, otherTree, TransformF, oBox, depth + 1, ref nearest_sqr, ref nearest_pair);

                } else {                            // 2 children
                    iChild1 = iChild1 - 1;
                    int iChild2 = index_list[idx + 1] - 1;

                    // descend closer box first
                    double d1Sqr = box_box_distsqr(iChild1, ref oBounds);
                    double d2Sqr = box_box_distsqr(iChild2, ref oBounds);
                    if ( d2Sqr < d1Sqr ) {
                        if ( d2Sqr < nearest_sqr )
                            find_nearest_triangles(iChild2, otherTree, TransformF, oBox, depth + 1, ref nearest_sqr, ref nearest_pair);
                        if ( d1Sqr < nearest_sqr )
                            find_nearest_triangles(iChild1, otherTree, TransformF, oBox, depth + 1, ref nearest_sqr, ref nearest_pair);
                    } else {
                        if (d1Sqr < nearest_sqr)
                            find_nearest_triangles(iChild1, otherTree, TransformF, oBox, depth + 1, ref nearest_sqr, ref nearest_pair);
                        if (d2Sqr < nearest_sqr)
                            find_nearest_triangles(iChild2, otherTree, TransformF, oBox, depth + 1, ref nearest_sqr, ref nearest_pair);
                    }

                }

            }
        }
    }
}
