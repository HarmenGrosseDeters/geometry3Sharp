using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// The share of an input's solid that an alpha wrap of it leaves out (MeshRobustRepair.RefuseWrapMissingVolume, #3494). A wrap encloses its input, so a
    /// point inside the input and outside the wrap is lost volume: the ball passed openings wider than alpha, and the wrap covers both sides of the surface.
    ///
    /// Measured along Grid x Grid lines through the bounding box in each of its three axes. The input's surface cuts a line into pieces, longer ones are cut to
    /// 1 / Pieces of the box, and each piece is asked at its midpoint. So a wall is met however thin it is, where the points of a grid lie beside it. A
    /// thin wall is met along one axis only, a thick body along all three: a point weighs 1 / sum of 1 / length over the pieces of the three axes through it.
    /// (That sum is how densely the lines of all axes sample the place, so the weights add up to the volume in both cases: the balance heuristic of sampling.)
    ///
    /// An open input with parts turned both ways has no exact inside, so a point counts only where three readings agree:
    /// - |generalized winding number| of the input as given above Winding,
    /// - the same for the oriented reference: between walls wound in mixed directions the two contradict each other,
    /// - at least half of the rays in Directions cross the input an odd number of times: the space between double walls gives an even number. Not asked
    ///   where the winding number is 1.5 or more (bodies in one another: an even number is right there).
    /// The rays are only shot from points outside the wrap. Measured on the 9 real files of #3494 that end in the wrap: 0 to 3.5 % for the right results, 75 to
    /// 96 % for the thin skins; the winding number alone gives 30 % for a right one.
    /// </summary>
    internal static class MeshRobustRepairWrapVolume
    {
        /// <summary> a wrap that leaves out more than this share is refused </summary>
        internal const double MaxMissingShare = 0.05;
        internal const double Winding = 0.6;
        internal const double SureWinding = 0.9;
        internal const double NestedWinding = 1.5;
        internal const int Grid = 48;
        internal const int Pieces = 8;
        // (where in its cell a line runs: not the center, where it would meet the edges of a regular mesh)
        const double LineU = 0.4142, LineV = 0.5772;
        const double Golden = 0.6180339887498949;
        internal const int Directions = 32;

        /// <summary> the share (0 to 1); NaN if the input has no solid on any of the lines </summary>
        /// <param name="winding"> the first two readings: SureWinding asks only for places closed in on nearly all sides, not for those under an open roof </param>
        /// <param name="parts"> parts of the reading: a place counts too if the surface of one of them alone closes it in </param>
        /// <param name="crossings"> (tests) false: the winding number of the wrap is asked at every place, as on the lines that meet an edge of the wrap </param>
        internal static double MissingShare(DMesh3 given, DMesh3 reference, DMesh3 wrap, bool parallel = true, int grid = Grid, double winding = Winding, List<DMesh3> parts = null, bool crossings = true)
        {
            AxisAlignedBox3d box = MeshRepairMetrics.TriangleBounds(given);
            if (given.TriangleCount == 0 || wrap.TriangleCount == 0 || !(box.Volume > 0))
                return double.NaN;
            var givenTree = tree(given, box.Center);
            var referenceTree = ReferenceEquals(given, reference) ? givenTree : tree(reference, box.Center);
            var wrapTree = tree(wrap, box.Center);
            var partTrees = new List<DMeshAABBTree3>();
            foreach (DMesh3 part in parts ?? new List<DMesh3>())
                partTrees.Add(tree(part, box.Center));
            var rays = directions();
            bool wrapCloses = crossings && wrap.IsClosed();
            int n = grid;
            // (summed per slab of lines in parallel, the slabs in order: deterministic)
            // the solid of slab i in the wrap (inWrap) or outside of it. Most wraps leave nothing out, so the places outside are asked first and the others only where they matter
            // (any: 1 at the first place found)
            Func<int, bool, bool, double> slab = (i, inWrap, any) => {
                double sum = 0;
                int axis = i / n, u = (axis + 1) % 3, v = (axis + 2) % 3;
                Vector3d size = box.Max - box.Min, direction = Vector3d.Zero, start = box.Min;
                direction[axis] = 1;
                double piece = size[axis] / Pieces;
                start[axis] -= piece;       // (outside, so that a side of the box is hit too)
                var hits = new List<int>();
                var cuts = new List<double>();
                var through = new List<Crossing>();
                for (int k = 0; k < n; ++k) {
                    Vector3d origin = start;
                    // (each line elsewhere in its cell: in step, all of them can pass bars that run along the axes)
                    double inU = LineU + k * Golden, inV = LineV + (i % n) * Golden;
                    origin[u] += (i % n + inU - Math.Floor(inU)) * (size[u] / n);
                    origin[v] += (k + inV - Math.Floor(inV)) * (size[v] / n);
                    var ray = new Ray3d(origin, direction);
                    hits.Clear();
                    givenTree.FindAllHitTriangles(ray, hits);
                    cuts.Clear();
                    for (int c = 0; c <= Pieces; ++c)
                        cuts.Add((c + 1) * piece);
                    foreach (int t in hits) {
                        double at = MeshQueries.TriangleIntersection(given, t, ray).RayParameter;
                        if (at > piece && at < (Pieces + 1) * piece)
                            cuts.Add(at);
                    }
                    cuts.Sort();
                    bool known = wrapCloses && cross(wrapTree, ray, hits, through);
                    int passed = 0;
                    for (int c = 1; c < cuts.Count; ++c) {
                        double length = cuts[c] - cuts[c - 1];
                        if (!(length > 0))
                            continue;
                        double middle = 0.5 * (cuts[c] + cuts[c - 1]);
                        Vector3d q = origin;
                        q[axis] += middle;
                        while (passed < through.Count && through[passed].At <= middle)
                            ++passed;
                        bool inside = known && passed % 2 == 1;
                        if (inside && inWrap == false)
                            continue;
                        double w = Math.Abs(givenTree.FastWindingFor(q, 0.5, winding, NestedWinding));
                        // (an open sheet beside a body takes from its winding number, and the rays that meet it are odd: the body's own surface closes the place in all the same. Not in a room whose inner walls are a part of their own: there the whole is empty)
                        DMeshAABBTree3 body = null;
                        for (int p = 0; w > 0.5 && p < partTrees.Count && body == null; ++p)
                            if (partTrees[p].Bounds.Contains(q) && Math.Abs(partTrees[p].FastWindingFor(q, winding)) > winding && crossed_oddly(partTrees[p], q, rays))
                                body = partTrees[p];
                        if (body == null && !(w > winding))
                            continue;
                        if (body == null && referenceTree != givenTree && !(Math.Abs(referenceTree.FastWindingFor(q, winding)) > winding))
                            continue;
                        // (in a slit as thin as the rounding of the coordinates the crossings say outside and the winding numbers inside: then of the input and of the wrap alike)
                        if (inside == false && (wrapTree.FastWindingFor(q, 0.5) > 0.5) != inWrap)
                            continue;
                        if (inWrap == false && !(body != null || w >= NestedWinding || crossed_oddly(givenTree, q, rays)))
                            continue;
                        if (any)
                            return 1;
                        sum += 1 / (size[axis] / length + size[u] / piece_length(givenTree, q, u, box) + size[v] / piece_length(givenTree, q, v, box));
                    }
                }
                return sum;
            };
            Func<bool, double[]> all = (inWrap) => {
                var sums = new double[3 * n];
                if (parallel)
                    gParallel.ForEach(Interval1i.Range(3 * n), i => { sums[i] = slab(i, inWrap, false); });
                else
                    for (int i = 0; i < 3 * n; ++i)
                        sums[i] = slab(i, inWrap, false);
                return sums;
            };
            double[] missing = all(false);
            double solid = 0, lost = 0;
            foreach (double m in missing)
                lost += m;
            if (lost > 0) {
                double[] kept = all(true);
                for (int i = 0; i < 3 * n; ++i)
                    solid += kept[i] + missing[i];
                return lost / solid;
            }
            // (nothing is left out: 0 if there is any solid)
            for (int i = 0; i < 3 * n; ++i)
                if (slab((i + n / 2) % (3 * n), true, true) > 0)
                    return 0;
            return double.NaN;
        }

        struct Crossing
        {
            public double At;
            public bool In;
        }

        // where the ray enters and leaves the closed surface of the tree, in order; false if that is not in and out in turn (a hit on an edge or a corner): then nothing is known
        static bool cross(DMeshAABBTree3 tree, Ray3d ray, List<int> hits, List<Crossing> crossings)
        {
            hits.Clear();
            crossings.Clear();
            tree.FindAllHitTriangles(ray, hits);
            foreach (int t in hits)
                crossings.Add(new Crossing { At = MeshQueries.TriangleIntersection(tree.Mesh, t, ray).RayParameter, In = tree.Mesh.GetTriNormal(t).Dot(ray.Direction) < 0 });
            crossings.Sort((a, b) => a.At.CompareTo(b.At));
            for (int c = 0; c < crossings.Count; ++c)
                if (crossings[c].In != (c % 2 == 0))
                    return false;
            return crossings.Count % 2 == 0;
        }

        /// <summary> the empty space of given that result keeps, closed in on nearly all sides by its surface, and wrap fills, as a share (0 or more) of the solid of result; NaN if that has none on the grid of points.
        /// Empty is a place with a winding number below 1/2 that most rays leave with an even number of crossings: in a body with parts turned both ways the winding number alone reads the solid as empty.
        /// Places closer than the clearance of MeshRobustRepairFilledOpenings to the surface do not count: there it is the wrap's own thickness </summary>
        internal static double FilledShare(DMesh3 given, DMesh3 result, DMesh3 wrap, bool parallel = true, int grid = Grid)
        {
            AxisAlignedBox3d box = MeshRepairMetrics.TriangleBounds(given);
            if (given.TriangleCount == 0 || result.TriangleCount == 0 || wrap.TriangleCount == 0)
                return double.NaN;
            DMeshAABBTree3 givenTree = tree(given, box.Center), resultTree = tree(result, box.Center), wrapTree = tree(wrap, box.Center);
            double clearance = MeshRobustRepairFilledOpenings.MinClearance * box.DiagonalLength;
            var rays = directions();
            var solid = new int[grid];
            var filled = new int[grid];
            Action<int> slab = (i) => {
                for (int j = 0; j < grid; ++j)
                    for (int k = 0; k < grid; ++k) {
                        // (each line elsewhere in its cell, as above)
                        double u = LineU + k * Golden, v = LineV + j * Golden;
                        Vector3d at = new Vector3d(i + 0.5, j + u - Math.Floor(u), k + v - Math.Floor(v)) / grid, size = box.Max - box.Min;
                        Vector3d q = box.Min + new Vector3d(at.x * size.x, at.y * size.y, at.z * size.z);
                        if (resultTree.FastWindingNumber(q) > 0.5)
                            ++solid[i];
                        else if (wrapTree.FastWindingNumber(q) > 0.5 && Math.Abs(givenTree.FastWindingNumber(q)) < 0.5
                                 && givenTree.FindNearestTriangle(q, clearance) == DMesh3.InvalidID && closed_in(resultTree, q, rays) && crossed_oddly(givenTree, q, rays) == false)
                            ++filled[i];
                    }
            };
            if (parallel)
                gParallel.ForEach(Interval1i.Range(grid), slab);
            else
                for (int i = 0; i < grid; ++i)
                    slab(i);
            int all = 0, lost = 0;
            for (int i = 0; i < grid; ++i) {
                all += solid[i];
                lost += filled[i];
            }
            return all > 0 ? lost / (double)all : double.NaN;
        }

        // at most one in ten directions leaves (a place whose walls the result lost is not kept)
        static bool closed_in(DMeshAABBTree3 tree, Vector3d q, Vector3d[] rays)
        {
            int free = 0;
            foreach (Vector3d r in rays)
                if (tree.FindNearestHitTriangle(new Ray3d(q, r)) == DMesh3.InvalidID && ++free > rays.Length / 10)
                    return false;
            return true;
        }

        // the length of the piece around q of the line through q along an axis
        static double piece_length(DMeshAABBTree3 tree, Vector3d q, int axis, AxisAlignedBox3d box)
        {
            double piece = (box.Max[axis] - box.Min[axis]) / Pieces, before = q[axis] - box.Min[axis];
            before -= Math.Floor(before / piece) * piece;
            Vector3d direction = Vector3d.Zero;
            direction[axis] = 1;
            return hit_distance(tree, new Ray3d(q, direction), piece - before) + hit_distance(tree, new Ray3d(q, -direction), before);
        }

        static double hit_distance(DMeshAABBTree3 tree, Ray3d ray, double limit)
        {
            int t = tree.FindNearestHitTriangle(ray, limit);
            return t == DMesh3.InvalidID ? limit : Math.Min(limit, MeshQueries.TriangleIntersection(tree.Mesh, t, ray).RayParameter);
        }

        internal static bool crossed_oddly(DMeshAABBTree3 tree, Vector3d q, Vector3d[] rays)
        {
            int odd = 0;
            foreach (Vector3d r in rays)
                odd += tree.FindAllHitTriangles(new Ray3d(q, r)) & 1;
            return 2 * odd >= rays.Length;
        }

        // (builds the cache of the winding number before the parallel queries)
        internal static DMeshAABBTree3 tree(DMesh3 mesh, Vector3d at)
        {
            var t = new DMeshAABBTree3(mesh, true);
            t.FastWindingNumber(at);
            return t;
        }

        // evenly spread directions (Fibonacci sphere), none along an axis
        internal static Vector3d[] directions()
        {
            var r = new Vector3d[Directions];
            for (int i = 0; i < r.Length; ++i) {
                double z = 1 - 2 * (i + 0.5) / r.Length, f = i * Math.PI * (3 - Math.Sqrt(5)), s = Math.Sqrt(1 - z * z);
                r[i] = new Vector3d(s * Math.Cos(f), s * Math.Sin(f), z);
            }
            return r;
        }
    }
}
