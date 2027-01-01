using System;

namespace g3
{
    // Nearest triangle among those that face a direction. A box also carries bounds of the normals of its triangles, so a subtree in which every triangle faces away is
    // skipped whole: without them a search beside a dense wall that faces away tests every triangle in range, only to find none (#4634)
    public partial class DMeshAABBTree3
    {
        /// <summary>
        /// For each box the smallest and largest x, y and z of the given normals of its triangles (6 doubles a box). Read-only afterwards, so several threads can share it.
        /// </summary>
        internal double[] BuildNormalBounds(Vector3d[] normals)
        {
            if (mesh_timestamp != mesh.ShapeTimestamp)
                throw new Exception("DMeshAABBTree3.BuildNormalBounds: mesh has been modified since tree construction");
            var bounds = new double[6 * box_to_index.Length];
            if (root_index >= 0)
                build_normal_bounds(root_index, normals, bounds);
            return bounds;
        }

        void build_normal_bounds(int iBox, Vector3d[] normals, double[] bounds)
        {
            Vector3d min = Vector3d.MaxValue, max = Vector3d.MinValue;
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {
                int n = index_list[idx];
                for (int i = 1; i <= n; ++i) {
                    Vector3d v = normals[index_list[idx + i]];
                    grow(ref min, ref max, ref v, ref v);
                }
            } else {
                int i0 = index_list[idx];
                int children = i0 < 0 ? 1 : 2;
                for (int k = 0; k < children; ++k) {
                    int child = k == 0 ? Math.Abs(i0) - 1 : index_list[idx + 1] - 1;
                    build_normal_bounds(child, normals, bounds);
                    int c = 6 * child;
                    Vector3d lo = new Vector3d(bounds[c], bounds[c + 1], bounds[c + 2]), hi = new Vector3d(bounds[c + 3], bounds[c + 4], bounds[c + 5]);
                    grow(ref min, ref max, ref lo, ref hi);
                }
            }
            int b = 6 * iBox;
            bounds[b] = min.x; bounds[b + 1] = min.y; bounds[b + 2] = min.z;
            bounds[b + 3] = max.x; bounds[b + 4] = max.y; bounds[b + 5] = max.z;
        }

        static void grow(ref Vector3d min, ref Vector3d max, ref Vector3d lo, ref Vector3d hi)
        {
            if (lo.x < min.x) min.x = lo.x;
            if (lo.y < min.y) min.y = lo.y;
            if (lo.z < min.z) min.z = lo.z;
            if (hi.x > max.x) max.x = hi.x;
            if (hi.y > max.y) max.y = hi.y;
            if (hi.z > max.z) max.z = hi.z;
        }

        // False only if normal.Dot(direction) <= 0 for every triangle of the box, as computed: the same three products and two sums as Vector3d.Dot, each with an argument at
        // least as large, and rounding keeps that order. So this needs no margin
        static bool may_face(double[] bounds, int iBox, ref Vector3d direction)
        {
            int b = 6 * iBox;
            double x = bounds[direction.x > 0 ? b + 3 : b] * direction.x;
            double y = bounds[direction.y > 0 ? b + 4 : b + 1] * direction.y;
            double z = bounds[direction.z > 0 ? b + 5 : b + 2] * direction.z;
            return x + y + z > 0;
        }

        struct FacingQuery
        {
            public Vector3d Point, Direction;
            public Vector3d[] Normals;
            public double[] Bounds;
            public double MaxDistSqr, Slack;
            public bool AnyWillDo;
            public int BestTid;
            public double BestDistSqr, BestDot;

            // The boxes are padded; the slack covers the rounding of the squared distances besides
            public double Limit { get { return BestTid == DMesh3.InvalidID ? MaxDistSqr : Math.Min(MaxDistSqr, BestDistSqr + Slack); } }
        }

        /// <summary>
        /// The nearest triangle within maxDistSqr (squared, inclusive) whose normal has a positive dot product with the direction; of equally near ones the one with the largest
        /// dot product, then the lowest ID. DMesh3.InvalidID if there is none. bounds are from BuildNormalBounds(normals). The result does not depend on the order of the search.
        /// </summary>
        internal int FindNearestFacingTriangle(Vector3d point, Vector3d direction, Vector3d[] normals, double[] bounds, double maxDistSqr, out double distSqr)
        {
            var q = facing_query(ref point, ref direction, normals, bounds, maxDistSqr);
            if (root_index >= 0 && may_face(bounds, root_index, ref direction))
                find_facing(root_index, ref q);
            distSqr = q.BestDistSqr;
            return q.BestTid;
        }

        /// <summary> True if a triangle within maxDistSqr (squared, inclusive) has a normal with a positive dot product with the direction. </summary>
        internal bool HasFacingTriangle(Vector3d point, Vector3d direction, Vector3d[] normals, double[] bounds, double maxDistSqr)
        {
            var q = facing_query(ref point, ref direction, normals, bounds, maxDistSqr);
            q.AnyWillDo = true;
            if (root_index >= 0 && may_face(bounds, root_index, ref direction))
                find_facing(root_index, ref q);
            return q.BestTid != DMesh3.InvalidID;
        }

        FacingQuery facing_query(ref Vector3d point, ref Vector3d direction, Vector3d[] normals, double[] bounds, double maxDistSqr)
        {
            if (mesh_timestamp != mesh.ShapeTimestamp)
                throw new Exception("DMeshAABBTree3.FindNearestFacingTriangle: mesh has been modified since tree construction");
            return new FacingQuery {
                Point = point, Direction = direction, Normals = normals, Bounds = bounds, MaxDistSqr = maxDistSqr,
                Slack = box_eps * box_eps * 1099511627776.0,        // 2^-40 of the squared size (box_eps is 2^-40 of the size)
                BestTid = DMesh3.InvalidID, BestDistSqr = double.MaxValue, BestDot = double.NegativeInfinity
            };
        }

        void find_facing(int iBox, ref FacingQuery q)
        {
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {
                int n = index_list[idx];
                for (int i = 1; i <= n; ++i) {
                    int tid = index_list[idx + i];
                    if (TriangleFilterF != null && TriangleFilterF(tid) == false)
                        continue;
                    double dot = q.Normals[tid].Dot(q.Direction);
                    if (!(dot > 0.0))
                        continue;
                    double dSqr = MeshQueries.TriDistanceSqr(mesh, tid, q.Point);
                    if (dSqr > q.MaxDistSqr)
                        continue;
                    if (q.BestTid == DMesh3.InvalidID || dSqr < q.BestDistSqr
                        || (dSqr == q.BestDistSqr && (dot > q.BestDot || (dot == q.BestDot && tid < q.BestTid)))) {
                        q.BestTid = tid;
                        q.BestDistSqr = dSqr;
                        q.BestDot = dot;
                        if (q.AnyWillDo)
                            return;
                    }
                }
                return;
            }

            int i0 = index_list[idx];
            if (i0 < 0) {
                i0 = -i0 - 1;
                if (may_face(q.Bounds, i0, ref q.Direction) && box_distance_sqr(i0, q.Point) <= q.Limit)
                    find_facing(i0, ref q);
                return;
            }
            i0 = i0 - 1;
            int i1 = index_list[idx + 1] - 1;
            double d0 = may_face(q.Bounds, i0, ref q.Direction) ? box_distance_sqr(i0, q.Point) : double.PositiveInfinity;
            double d1 = may_face(q.Bounds, i1, ref q.Direction) ? box_distance_sqr(i1, q.Point) : double.PositiveInfinity;
            if (d1 < d0) {      // the nearer box first
                (i0, i1) = (i1, i0);
                (d0, d1) = (d1, d0);
            }
            if (d0 <= q.Limit)
                find_facing(i0, ref q);
            if (q.AnyWillDo && q.BestTid != DMesh3.InvalidID)
                return;
            if (d1 <= q.Limit)
                find_facing(i1, ref q);
        }
    }
}
