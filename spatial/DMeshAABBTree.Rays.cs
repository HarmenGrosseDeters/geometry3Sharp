using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using System.Diagnostics;

// Box tree: ray and segment queries against the triangles
namespace g3
{
    public partial class DMeshAABBTree3
    {
        /// <summary>
        /// Does this ISpatial implementation support ray-triangle intersection? (yes)
        /// </summary>
        public bool SupportsTriangleRayIntersection { get { return true; } }

        /// <summary>
        /// Find id of first triangle that ray hits (smallest ray parameter, the lowest id among equal ones), strictly
        /// closer than fMaxDist along the ray, or return DMesh3.InvalidID. Hits behind the ray origin are ignored; both
        /// front and back faces are hit. The ray direction must be normalized, otherwise this throws.
        /// Use MeshQueries.TriangleIntersection() to get the hit point / ray parameter.
        /// </summary>
        public virtual int FindNearestHitTriangle(Ray3d ray, double fMaxDist = double.MaxValue)
        {
            if (mesh_timestamp != mesh.ShapeTimestamp)
                throw new Exception("DMeshAABBTree3.FindNearestHitTriangle: mesh has been modified since tree construction");
            if (ray.Direction.IsNormalized == false)
                throw new Exception("DMeshAABBTree3.FindNearestHitTriangle: ray direction is not normalized");

            // (no limit is double.MaxValue: a missed box is +infinity (box_ray_intersect_t), so it is skipped by the <=
            // test; a float.MaxValue limit lost every hit farther than 3.4e38, ie any mesh of that size)
            double fNearestT = (fMaxDist < double.MaxValue) ? fMaxDist : double.MaxValue;
            int tNearID = DMesh3.InvalidID;
            Vector3d d = ExactRayTriangle.LineDirection(ray.Origin, ray.Direction);
            find_hit_triangle(root_index, ref ray, ref d, ref fNearestT, ref tNearID);
            return tNearID;
        }

        /// <summary> FindNearestHitTriangle(ray) != DMesh3.InvalidID, but the search ends at the first triangle that the ray hits </summary>
        internal bool HitsAnyTriangle(Ray3d ray)
        {
            int hit = DMesh3.InvalidID;
            return HitsAnyTriangle(ray, ref hit);
        }

        /// <summary> HitsAnyTriangle(ray), with the triangle found in hit. The one that hit has before is asked first: rays beside each other are mostly stopped by the same one </summary>
        internal bool HitsAnyTriangle(Ray3d ray, ref int hit)
        {
            if (mesh_timestamp != mesh.ShapeTimestamp)
                throw new Exception("DMeshAABBTree3.HitsAnyTriangle: mesh has been modified since tree construction");
            if (ray.Direction.IsNormalized == false)
                throw new Exception("DMeshAABBTree3.HitsAnyTriangle: ray direction is not normalized");
            Vector3d d = ExactRayTriangle.LineDirection(ray.Origin, ray.Direction);
            return (hit != DMesh3.InvalidID && hits_triangle(hit, ref ray, ref d)) || hits_any_triangle(root_index, ref ray, ref d, ref hit);
        }

        bool hits_triangle(int tid, ref Ray3d ray, ref Vector3d lineDirection)
        {
            if (TriangleFilterF != null && TriangleFilterF(tid) == false)
                return false;
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            mesh.GetTriVertices(tid, ref a, ref b, ref c);
            // (a parameter of double.MaxValue or more is no hit for FindNearestHitTriangle either)
            return IntrRay3Triangle3.Intersects(ref ray, ref lineDirection, ref a, ref b, ref c, out double t) && t < double.MaxValue;
        }

        bool hits_any_triangle(int iBox, ref Ray3d ray, ref Vector3d lineDirection, ref int hit)
        {
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {
                int num_tris = index_list[idx];
                for (int i = 1; i <= num_tris; ++i)
                    if (hits_triangle(index_list[idx + i], ref ray, ref lineDirection)) {
                        hit = index_list[idx + i];
                        return true;
                    }
                return false;
            }
            int first = index_list[idx];
            if (first < 0) {
                first = -first - 1;
                return box_ray_intersect_t(first, ray) <= double.MaxValue && hits_any_triangle(first, ref ray, ref lineDirection, ref hit);
            }
            first -= 1;
            int second = index_list[idx + 1] - 1;
            double t1 = box_ray_intersect_t(first, ray), t2 = box_ray_intersect_t(second, ray);
            if (t2 < t1) {
                (first, second) = (second, first);
                (t1, t2) = (t2, t1);
            }
            return t1 <= double.MaxValue && hits_any_triangle(first, ref ray, ref lineDirection, ref hit)
                || t2 <= double.MaxValue && hits_any_triangle(second, ref ray, ref lineDirection, ref hit);
        }

        protected void find_hit_triangle(int iBox, ref Ray3d ray, ref double fNearestT, ref int tID)
        {
            Vector3d d = ExactRayTriangle.LineDirection(ray.Origin, ray.Direction);
            find_hit_triangle(iBox, ref ray, ref d, ref fNearestT, ref tID);
        }

        // (lineDirection: the ray's ExactRayTriangle.LineDirection, once per query)
        void find_hit_triangle(int iBox, ref Ray3d ray, ref Vector3d lineDirection, ref double fNearestT, ref int tID)
        {
            int idx = box_to_index[iBox];
            if ( idx < triangles_end ) {            // triange-list case, array is [N t1 t2 ... tN]
                Triangle3d tri = new Triangle3d();
                int num_tris = index_list[idx];
                for (int i = 1; i <= num_tris; ++i) {
                    int ti = index_list[idx + i];
                    if (TriangleFilterF != null && TriangleFilterF(ti) == false)
                        continue;

                    mesh.GetTriVertices(ti, ref tri.V0, ref tri.V1, ref tri.V2);
                    double rayt;
                    if (IntrRay3Triangle3.Intersects(ref ray, ref lineDirection, ref tri.V0, ref tri.V1, ref tri.V2, out rayt)) {
                        // ties (a ray through a shared edge or vertex) go to the lowest id, as in
                        // MeshQueries.FindHitTriangle_LinearSearch: otherwise the traversal order, which the absolute box
                        // padding changes with the scale, picked the triangle
                        if (rayt < fNearestT || (rayt == fNearestT && ti < tID)) {
                            fNearestT = rayt;
                            tID = ti;
                        }
                    }
                    //IntrRay3Triangle3 ray_tri_hit = new IntrRay3Triangle3(ray, tri);
                    //if ( ray_tri_hit.Find() ) {
                    //    if ( ray_tri_hit.RayParameter < fNearestT ) {
                    //        fNearestT = ray_tri_hit.RayParameter;
                    //        tID = ti;
                    //    }
                    //}
                }

            } else {                                // internal node, either 1 or 2 child boxes
                double e = MathUtil.ZeroTolerancef;

                int iChild1 = index_list[idx];
                if ( iChild1 < 0 ) {                 // 1 child, descend if nearer than cur min-dist
                    iChild1 = (-iChild1) - 1;
                    double fChild1T = box_ray_intersect_t(iChild1, ray);
                    if (fChild1T <= fNearestT + e) {
                        find_hit_triangle(iChild1, ref ray, ref lineDirection, ref fNearestT, ref tID);
                    }

                } else {                            // 2 children, descend closest first
                    iChild1 = iChild1 - 1;
                    int iChild2 = index_list[idx + 1] - 1;

                    double fChild1T = box_ray_intersect_t(iChild1, ray);
                    double fChild2T = box_ray_intersect_t(iChild2, ray);
                    if (fChild1T < fChild2T) {
                        if (fChild1T <= fNearestT + e) {
                            find_hit_triangle(iChild1, ref ray, ref lineDirection, ref fNearestT, ref tID);
                            if (fChild2T <= fNearestT + e) {
                                find_hit_triangle(iChild2, ref ray, ref lineDirection, ref fNearestT, ref tID);
                            }
                        }
                    } else {
                        if (fChild2T <= fNearestT + e) {
                            find_hit_triangle(iChild2, ref ray, ref lineDirection, ref fNearestT, ref tID);
                            if (fChild1T <= fNearestT + e) {
                                find_hit_triangle(iChild1, ref ray, ref lineDirection, ref fNearestT, ref tID);
                            }
                        }
                    }

                }
            }
        }








        /// <summary>
        /// Find the ids of all the triangles that the ray intersects, strictly closer than fMaxDist to the ray origin,
        /// and append them to hitTriangles if it is not null (in no particular order).
        /// Returns count of triangles. The ray direction must be normalized, otherwise this throws.
        /// </summary>
        public virtual int FindAllHitTriangles(Ray3d ray, List<int> hitTriangles = null, double fMaxDist = double.MaxValue)
        {
            if (mesh_timestamp != mesh.ShapeTimestamp)
                throw new Exception("DMeshAABBTree3.FindNearestHitTriangle: mesh has been modified since tree construction");
            if (ray.Direction.IsNormalized == false)
                throw new Exception("DMeshAABBTree3.FindNearestHitTriangle: ray direction is not normalized");

            // (no limit is double.MaxValue, see FindNearestHitTriangle)
            double fUseMaxDist = (fMaxDist < double.MaxValue) ? fMaxDist : double.MaxValue;
            Vector3d d = ExactRayTriangle.LineDirection(ray.Origin, ray.Direction);
            int nCount = find_all_hit_triangles(root_index, hitTriangles, ref ray, ref d, fUseMaxDist, false);
            return nCount;
        }

        /// <summary>
        /// The parity (0 or 1) of the crossings of the segment from origin to origin + length * direction with a closed mesh, or -1 if it is not decided: a triangle that the
        /// line crosses is nearly parallel to it, so that the place of the crossing is not known well enough. direction: a unit vector. The ends must not be on or next to
        /// the mesh (nearer than about 1e-11 of the coordinates). Counts as IsInside does (ExactRayTriangle.RayHitPerturbedDirection), but looks only at the boxes along the segment.
        /// </summary>
        internal int SegmentParity(Vector3d origin, Vector3d direction, double length)
        {
            if (mesh_timestamp != mesh.ShapeTimestamp)
                throw new Exception("DMeshAABBTree3.SegmentParity: mesh has been modified since tree construction");
            Ray3d ray = new Ray3d(origin, direction, true);
            Vector3d lineDirection = ExactRayTriangle.LineDirection(ray.Origin, ray.Direction);
            int hits = segment_crossings(root_index, ref ray, ref lineDirection, length);
            return hits < 0 ? -1 : hits & 1;
        }

        int segment_crossings(int iBox, ref Ray3d ray, ref Vector3d lineDirection, double length)
        {
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {
                int hits = 0;
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                for (int i = 1; i <= index_list[idx]; ++i) {
                    mesh.GetTriVertices(index_list[idx + i], ref a, ref b, ref c);
                    if (ExactRayTriangle.RayHitPerturbedDirection(ray.Origin, lineDirection, a, b, c) == ExactRayTriangle.Miss) continue;
                    Vector3d n = (b - a).Cross(c - a);
                    double along = n.Dot(ray.Direction);
                    if (!(Math.Abs(along) > 1e-4 * n.Length)) return -1;
                    if (n.Dot(a - ray.Origin) / along < length) hits++;
                }
                return hits;
            }
            double reach = length + MathUtil.ZeroTolerancef;
            int child = index_list[idx];
            if (child < 0) {
                child = (-child) - 1;
                return box_ray_intersect_t(child, ray) <= reach ? segment_crossings(child, ref ray, ref lineDirection, length) : 0;
            }
            int sum = 0;
            for (int k = 0; k < 2; ++k) {
                child = index_list[idx + k] - 1;
                if (!(box_ray_intersect_t(child, ray) <= reach)) continue;
                int hits = segment_crossings(child, ref ray, ref lineDirection, length);
                if (hits < 0) return -1;
                sum += hits;
            }
            return sum;
        }

        protected int find_all_hit_triangles(int iBox, List<int> hitTriangles, ref Ray3d ray, double fMaxDist)
        {
            Vector3d d = ExactRayTriangle.LineDirection(ray.Origin, ray.Direction);
            return find_all_hit_triangles(iBox, hitTriangles, ref ray, ref d, fMaxDist, false);
        }

        // perturbed: count the crossings of the perturbed ray (ExactRayTriangle.RayHitPerturbedDirection: a ray through an edge
        // or a vertex crosses exactly one triangle of a closed fan), for IsInside's parity; else the hits of the
        // closed triangles (IntrRay3Triangle3)
        int find_all_hit_triangles(int iBox, List<int> hitTriangles, ref Ray3d ray, ref Vector3d lineDirection, double fMaxDist, bool perturbed)
        {
            int hit_count = 0;

            int idx = box_to_index[iBox];
            if ( idx < triangles_end ) {            // triange-list case, array is [N t1 t2 ... tN]
                Triangle3d tri = new Triangle3d();
                int num_tris = index_list[idx];
                for (int i = 1; i <= num_tris; ++i) {
                    int ti = index_list[idx + i];
                    if (TriangleFilterF != null && TriangleFilterF(ti) == false)
                        continue;

                    mesh.GetTriVertices(ti, ref tri.V0, ref tri.V1, ref tri.V2);
                    if (perturbed) {
                        // (only for IsInside, which casts an unbounded ray: no distance)
                        if (ExactRayTriangle.RayHitPerturbedDirection(ray.Origin, lineDirection, tri.V0, tri.V1, tri.V2) != ExactRayTriangle.Miss) {
                            if (hitTriangles != null)
                                hitTriangles.Add(ti);
                            hit_count++;
                        }
                        continue;
                    }
                    double rayt;
                    if (IntrRay3Triangle3.Intersects(ref ray, ref lineDirection, ref tri.V0, ref tri.V1, ref tri.V2, out rayt)) {
                        if (rayt < fMaxDist) {
                            if (hitTriangles != null)
                                hitTriangles.Add(ti);
                            hit_count++;
                        }
                    }
                    //IntrRay3Triangle3 ray_tri_hit = new IntrRay3Triangle3(ray, tri);
                    //if (ray_tri_hit.Find()) {
                    //    if (ray_tri_hit.RayParameter < fMaxDist) {
                    //        if (hitTriangles != null)
                    //            hitTriangles.Add(ti);
                    //        hit_count++;
                    //    }
                    //}
                }

            } else {                                // internal node, either 1 or 2 child boxes
                double e = MathUtil.ZeroTolerancef;

                int iChild1 = index_list[idx];
                if ( iChild1 < 0 ) {                 // 1 child, descend if nearer than cur min-dist
                    iChild1 = (-iChild1) - 1;
                    double fChild1T = box_ray_intersect_t(iChild1, ray);
                    if (fChild1T <= fMaxDist + e)
                        hit_count += find_all_hit_triangles(iChild1, hitTriangles, ref ray, ref lineDirection, fMaxDist, perturbed);

                } else {                            // 2 children, descend closest first
                    iChild1 = iChild1 - 1;
                    int iChild2 = index_list[idx + 1] - 1;

                    double fChild1T = box_ray_intersect_t(iChild1, ray);
                    if (fChild1T <= fMaxDist + e)
                        hit_count += find_all_hit_triangles(iChild1, hitTriangles, ref ray, ref lineDirection, fMaxDist, perturbed);

                    double fChild2T = box_ray_intersect_t(iChild2, ray);
                    if (fChild2T <= fMaxDist + e) 
                        hit_count += find_all_hit_triangles(iChild2, hitTriangles, ref ray, ref lineDirection, fMaxDist, perturbed);
                }
            }

            return hit_count;
        }
    }
}
